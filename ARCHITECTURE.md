# MocapStreamer 構造・仕組み・低遅延化メモ

> このドキュメントは MocapStreamer 全体の構成、データフロー、および低遅延化のために実施した最適化をまとめたリビングドキュメントです。仕様変更や最適化を行った際は、該当セクションと末尾の変更履歴を随時更新します。

---

## 1. 全体アーキテクチャとデータフロー

```text
┌─────────────────────────────────────┐
│ iPhone (ios/MocapStreamer)          │
│ ・60Hz カメラ (最小解像度 YUV420)     │
│ ・顔向き (Vision FaceRectangles)     │
│ ・緑LED 2点検出 (YCbCr直読み <0.2ms)  │
│ ・One Euro Filter (低遅延調整済み)    │
└──────────────┬──────────────────────┘
               │ UDP 9000 (JSON ~300B / 60Hz)
               ▼
┌──────────────────────────────────────────────────────────┐
│ PC 統合アプリ (pc_receiver/mapper_app.py)                 │
│                                                          │
│  [MocapReceiver] (UDP 9000, drain_latest=True)           │
│  [EmbeddedBleManager] (bleak自動接続: MocapGlove-R / -L)  │
│  [GloveUdpReceiver] (UDP 9001, 外部ブリッジ任意)           │
│                 │                                        │
│                 ▼ パケット到達で即時起床 / 120Hz維持        │
│  [MapperRuntime] -> [UnifiedMapperEngine]                │
│   ・SensorSnapshot へ全入力を統合                          │
│   ・ActionRule (AND条件 + 余白 + hold/tap)               │
│   ・AxisRule   (連続入力 + 条件ゲート -> マウス移動/ホイール)│
│   ・game / desktop モード分離 + 長押しジェスチャー切替      │
│                 │                                        │
│      ┌──────────┴──────────┐                             │
│      ▼                     ▼                             │
│  [/dev/uinput]        [Web UI :8765]                     │
│  仮想キーボード         白モノクロ Liquid Glass UI         │
│  仮想マウス (分離)      センサー可視化・ルール編集・遅延表示 │
└──────────────────────────────────────────────────────────┘
               ▲
               │ BLE GATT Notify (27B binary / 120Hz / 7.5-15ms要求)
┌──────────────┴──────────────────────┐
│ XIAO nRF52840 Sense ×2 (右 / 左)     │
│ (firmware/xiao_glove/xiao_glove.ino)│
│ ・フレックスセンサ5本 (A0-A4, 12bit)  │
│ ・内蔵IMU LSM6DS3 (I2C 400kHz)       │
│ ・振動モーター (D6/D7, SHOTコマンド)  │
└─────────────────────────────────────┘
```

---

## 2. 主要ファイルと役割

| パス | 役割 |
|---|---|
| `pc_receiver/mapper_app.py` | 統合デスクトップアプリ本体。iPhone UDP(9000)受信、内蔵BLE自動接続(`EmbeddedBleManager`)、120Hzランタイムループ(`MapperRuntime`)、Web UI用HTTP API(`127.0.0.1:8765`)、単一インスタンス起動制御を担当。 |
| `pc_receiver/mapper_engine.py` | 入力融合と変換エンジン。`CHANNEL_SPECS`、`SensorSnapshot`、`ActionRule`/`AxisRule` 評価、`DryRunInputBackend` / `UInputMouseKeyboardBackend`（仮想キーボード・仮想マウス分離＋バッチ `syn()`）を実装。 |
| `pc_receiver/mocap_receiver.py` | iPhone UDP 9000 受信用スレッド。シーケンス順管理、ドロップ計測、最新パケット一括ドレイン(`drain_latest`)、ローカルIP候補検出。 |
| `pc_receiver/ble_glove_bridge.py` | XIAO の 27byte バイナリBLE通知（`<BB5HBh6h`）デコーダ（`mapper_app.py` の内蔵BLEから直接利用）。 |
| `pc_receiver/web_ui/index.html` | 白ベースモノクロの Liquid Glass Web UI（`color-scheme: only light` / `darkreader-lock`、絵文字不使用）。キー割当・マウス軸・ライブセンサー＆遅延表示・プロファイル管理・BLEコマンド送信・仮想テストを搭載。 |
| `pc_receiver/profiles/mapper/` | `game/` と `desktop/` に分離されたプロファイルJSON（例: `game/fps_face_ads_gyro.json` で顔エイム＋ADS中のみ右手ジャイロ微調整）。 |
| `firmware/xiao_glove/xiao_glove.ino` | 左右共通の XIAO ファームウェア。指5本＋IMU6軸＋ショットフラグ＋モーター状態を27byteでBLE通知。`HAND_IS_LEFT` で左右切替。 |
| `firmware/platformio.ini` | PlatformIO ビルド設定（`xiao_right` / `xiao_left` 環境で `-DHAND_IS_LEFT=0/1` を自動切替）。 |
| `ios/MocapStreamer/` | iPhone用 SwiftUI + AVFoundation + Vision アプリ。60Hzカメラ駆動、顔向き検出、超軽量YCbCr緑LED2点検出、One Euro Filter、Network.framework UDP送信。 |

---

## 3. 主要な仕組み

### 3.1 センサー統合チャンネル（`mapper_engine.py`）
- **顔 (`face.*`)**: `detected`, `yaw`, `pitch`, `roll`, `x`, `y`, `size`
- **緑LED (`led.*`)**:
  - 単体/左右: `led.present`, `led.x/y/size`, `led.left.*`, `led.right.*`, `led.both_present`
  - 2点関係（両手LED同時検出時のみ有効・片手時の誤爆防止）:
    - `led.distance`: 2点間の直線距離（近いほど小）
    - `led.dx`: `abs(led.right.x - led.left.x)`（小さいほどX座標一致＝**上下並び**）
    - `led.dy`: `abs(led.right.y - led.left.y)`（小さいほどY座標一致＝**左右並び**、`led.dx <= 0.08` と `led.dy >= 0.15` のANDで「上下に離れて並んだ状態」を安定判定）
- **左右グローブ (`glove.right.*` / `glove.left.*`)**:
  - `connected`, `thumb/index/middle/ring/pinky`, `fist`, `open`, `shot`
  - IMU: `ax/ay/az`, `accel_mag`, `gx/gy/gz`, `gyro_mag`

### 3.2 ルール評価と出力
- **ActionRule**: 複数条件のAND判定（`>=`, `<=`, `between`, `outside`）＋ヒステリシス（余白）＋抑止（`suppresses`）で `hold` または `tap` 出力。
- **AxisRule**: 連続センサー値をデッドゾーン・カーブ・感度・最大速度で変換して `mouse_x` / `mouse_y` / `mouse_wheel` へ出力。`conditions` を設定すると条件一致中のみ軸が有効化（例: 親指ADS中のみ右手ジャイロ精密補正）。
- **Wayland (`/dev/uinput`) 対策**: 仮想キーボードと仮想マウスを2つの別デバイスとして作成することで、Arch Linux / KDE Plasma (Wayland) / libinput 上で確実に認識させる。

---

## 4. 低遅延化のために実施したこと

### 4.1 XIAO ファームウェア（最大効果: 約50〜80ms短縮）
1. **送信周期を 60Hz → 120Hz 化**: `SEND_INTERVAL_US = 8333`（約8.3ms間隔）。
2. **EMAフィルタの高速化**: `EMA_ALPHA` を `0.25f` → `0.50f` に引き上げ（120Hzと合わせて時定数を約50ms → 約8msへ短縮）。
3. **ADCオーバーサンプリング削減**: `ADC_OVERSAMPLES` を `16` → `4` に削減し、5指分のADC読み取り時間を1/4化。
4. **BLE接続間隔の短縮要求**: `BLE.setConnectionInterval(0x0006, 0x000C)` で **7.5〜15ms** をペリフェラルから要求。
5. **IMU I2C 高速化**: `initImu()` 内で `Wire.setClock(400000)`（400kHz Fast Mode）を設定。
6. **BLE通知を最優先化＆USB Serial詰まり防止**: `sendBlePacket()` を `sendPacket()` より先に実行し、`!Serial` または BLE接続中に送信バッファ空き不足（`< 64`）の場合はシリアルJSON出力をスキップ。

### 4.2 PC 受信・マッパー・uinput（約5〜20ms短縮＋ジッタ低減）
1. **UDP最新パケット一括ドレイン**: `MocapReceiver(drain_latest=True)` と `GloveUdpReceiver` でソケットに溜まったパケットをノンブロッキングで一括消費し、常に最新フレームのみを即時処理（`SO_RCVBUF = 65536` も適用）。
2. **uinput `syn()` のバッチ化**: `UnifiedMapperEngine.update()` 内で `begin_batch()` / `flush()` を呼び、1ティック内の全キーボード・マウス更新に対して `syn()` をデバイスごとに最大1回に集約。
3. **120Hz フォールバックループ**: `MapperRuntime._loop()` の待機上限を 60Hz → **120Hz (8.3ms)** に高速化（パケット到達時は `_wake.set()` で0ms即時起床を維持）。
4. **遅延メトリクスの可視化**: `loop_ms`・`iphone_rx_hz`・`glove_right_hz`・`glove_left_hz` を `/api/state` および Web UI のセンサー画面へ表示。

### 4.3 iOS アプリ（約15〜25ms短縮＋上下並び安定化）
1. **既定プリセットを `.full60Hz` 化**: 緑LEDモード時の顔トラッキングも交互30Hzではなく毎フレーム60Hzで推論。
2. **One Euro Filter の低遅延チューニング**:
   - `FaceFilterBank`: `yaw/pitch` を `minCutoff: 2.5, beta: 0.18` へ高速化。
   - `HandFilterBank`: `x/y` を `minCutoff: 3.5, beta: 0.30` へ高速化。
3. **緑LED上下並び時のラベル反転防止**: `MotionTracker.swift` で2点LEDのX差 `< 0.06` のとき、前フレーム位置からの移動距離最小で `led_left` / `led_right` を維持し、フィルタ飛びを防止。

### 4.4 OS / ネットワーク側の推奨設定（Arch Linux）
- **BlueZ BLE接続間隔の許可**: `/etc/bluetooth/main.conf` の `[LE]` セクションに以下を設定して `sudo systemctl restart bluetooth`:
  ```ini
  [LE]
  MinConnectionInterval=6
  MaxConnectionInterval=12
  ConnectionLatency=0
  ```
- **iPhone ↔ PC 接続**: Wi-Fi より **USBテザリング有線接続（`172.20.10.x`）** の方がジッタ・遅延ともに最小。

---

## 5. 開発・テスト・書き込みコマンド早見表

- **PCテスト実行**:
  ```fish
  python3 -m unittest discover -s ~/MocapStreamer/pc_receiver -p "test_*.py" -v
  ```
- **PCアプリ起動**:
  ```fish
  python3 ~/MocapStreamer/pc_receiver/mapper_app.py
  ```
- **XIAO ファームウェア書き込み（PlatformIO）**:
  ```fish
  # 右手 (MocapGlove-R)
  ~/.platformio/penv/bin/pio run -d ~/MocapStreamer/firmware -e xiao_right -t upload
  # 左手 (MocapGlove-L)
  ~/.platformio/penv/bin/pio run -d ~/MocapStreamer/firmware -e xiao_left -t upload
  ```

---

## 6. 変更履歴（Changelog）

- **2026-12-30**:
  - Web UI (`pc_receiver/web_ui/index.html`) で正規化チャンネル（指・LED座標・距離・`led.dx`/`led.dy` など）の条件値・デッドゾーン・軸の中心値/DZ・センサー表示・仮想テストを **`0〜100%` 表示／入力（上限100%クランプ付き）** に統一（内部JSONは従来どおり `0.0〜1.0` で後方互換を維持）。
  - Web UI の条件エディタ（キー割当・マウス軸条件・モード切替ジェスチャー）およびマウス軸（中心値・デッドゾーン）に **双方向スライダー・基準ガイド・全センサー系統対応SVGアニメーションプレビュー（接続中は実測ライブ値を薄いゴーストで重畳表示）** を追加。
  - SVG アニメーションを調整：顔の向き（Yaw/Pitch/Roll）の鼻表現修正、`face.size` を顔アイコン拡縮へ変更、指の曲げ伸ばし `0%` を床と平行に修正し、指1本のガイド文字を削除。条件の `余白` 表記をすべて `デッドゾーン` へ統一し、右上の `全解放` を赤背景白文字の `緊急停止` ボタンへ変更。
  - Web UI の `一覧` タブを強化し、各プリセットに **複製・削除ボタン** を追加（`DELETE /api/profiles/{id}` 連携、ヘッダーはシンプル構成を維持）。
  - `キー` 画面に現在の **プロファイル表示バー**（モードタグ＋`19px`太字の表示名・ファイル名非表示・別名保存・一覧切替）を追加し、削除・別名保存・複製を **カスタム Liquid Glass モーダルポップアップ** に統一。
  - `mapper_app.py` の `delete_profile_by_id()` が旧配置（`profiles/mapper/<id>.json`、例: `fps_glove_led.json`）を削除できなかった不具合を `_resolve_profile_path()` 利用へ修正し、`mode_toggle.json` をプロファイル一覧・削除対象から除外。
  - **Windows 対応**: `mapper_engine.py` に標準 `ctypes` のみで動作する `WindowsSendInputBackend` と `create_native_input_backend()`（Linux: `/dev/uinput`、Windows: `SendInput` 自動切替）を追加し、ダブルクリック起動用の `pc_receiver/start_windows.bat` を同梱。
  - `終了` 確認も含め、Web UI からブラウザ標準の `confirm()` / `prompt()` / `alert()` をすべて廃止し、カスタム Liquid Glass モーダルへ統一。
  - **A案（使い勝手向上）**: `last_session.json` による前回モード／プロファイル自動復元、未保存変更時の離脱・切替・終了警告（カスタムモーダル＋`beforeunload`）、および `一覧` タブでの **JSON インポート／エクスポート** を追加。
  - **B案（XIAO 内蔵フラッシュ保存）**: `xiao_glove.ino` で mbed KVStore (`/kv/mocap_glove_cal`) を使い、`o`/`OPEN`/`b`/`BENT` のキャリブレーション値を本体フラッシュへ永続化・起動時自動復元（`RESETCAL` で初期化）。
  - **C案（Windows スキャンコード対応）**: `WindowsSendInputBackend` に PS/2 Set 1 ハードウェアスキャンコード（`KEYEVENTF_SCANCODE`）送信を追加し、フルスクリーン 3D ゲームの入力互換性を強化。
  - **iOS UI 統一**: `ContentView.swift` / `CameraPreviewView.swift` を OLED 向けの **黒ベース・モノクロ Liquid Glass**（`preferredColorScheme(.dark)`・絵文字不使用・白開始/赤停止ボタン・モノクロ高コントラストオーバーレイ）へ刷新し、2点LED検出時に `X差 / Y差 (%)` を iPhone 上へ表示。
  - Web UI 条件カードの `>=` / `<=` / `範囲内` / `範囲外` を視覚化：プルダウンを `以上 (>=)` / `以下 (<=)` に変更し、**スライダー上で ON になる範囲を黒塗り**、さらに **SVG アニメーション小窓内に ON 範囲（扇形・帯・円内外）を直接網掛け表示**（テキストバッジは廃止）。
  - **ルール連動ハプティクス（単発・連続リコイル）**: `ActionRule` に `haptic`（`right` / `left` / `both`）と `haptic_repeat_ms`（`0`=単発、`>0`=長押し中の連続振動間隔）を追加し、`mapper_app.py` から非同期で BLE `SHOT` を送信。Web UI ルール編集パネルと `game/fps_face_ads_gyro.json` の射撃ルール（右手・`150ms`連続）に反映。
  - `face.yaw` の SVG プレビューを正面顔から **真上視点（上=モニター、下=自分）＋扇形 ON 網掛け** へ変更し、左右回転の向きを直感化。
- **2026-12-31**:
  - **マウス軸の時間ベーススムージング**: `AxisRule` に `smoothing`（`0.0〜0.95`、60Hz基準 `dt` 補正 EMA、停止時1.4倍高速減衰）を追加し、Web UI マウス軸編集パネルに `滑らかさ` スライダー（`0〜95%`）を実装。`game/fps_face_ads_gyro.json` の顔 Yaw/Pitch へ `smoothing: 0.55` を適用。
  - **マウス軸 3モード対応**: `AxisRule` に `axis_mode`（`rate`=速度 / `relative`=1対1差分 / `hybrid`=中央1対1・端で連続旋回）と `edge_zone`（ハイブリッド旋回開始の境目）を追加し、Web UI で即比較できるようにした。
- **2026-12-29**:
  - 緑LEDの上下並び検知用チャンネル `led.dx` / `led.dy` を追加（`mapper_engine.py`・Web UI・テスト）。
  - iOS側で2点LED上下並び時の左右ラベル反転によるフィルタ飛びを防止（`MotionTracker.swift`）。
  - 全層の低遅延化を実装（XIAO 120Hz/EMA 0.50/BLE 7.5-15ms/I2C 400kHz/BLE優先、PC UDPドレイン/120Hzループ/uinputバッチ`syn()`/遅延メトリクス表示、iOS `.full60Hz`既定/OneEuroFilter高速化）。
  - PlatformIO ビルド環境 `firmware/platformio.ini`（`xiao_right` / `xiao_left`）を追加し、左右XIAO実機へ書き込み確認。
  - 本ドキュメント `ARCHITECTURE.md` を作成。
