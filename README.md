# MocapStreamer (iOS 60Hz Vision Mocap -> PC UDP/JSON)

iPhoneのカメラを **60Hz** で駆動し、Apple Visionフレームワークを使って **手の位置（＋ピンチ・開閉）** と **顔の向き（Yaw / Pitch / Roll）** を軽量に抽出し、同一Wi-Fi上のPCへ **UDP + JSON** で低遅延送信するiOSアプリ＆Python受信ライブラリです。

---

## 構成

```text
MocapStreamer/
├── ios/
│   ├── MocapStreamer.xcodeproj/      # Xcodeでそのまま開けるプロジェクト
│   ├── project.yml                   # XcodeGen定義（任意）
│   └── MocapStreamer/
│       ├── App/MocapStreamerApp.swift
│       ├── Models/MotionPacket.swift     # UDP JSONパケット定義・最適化プリセット
│       ├── Tracking/OneEuroFilter.swift  # 低遅延スムージング（One Euro Filter）
│       ├── Tracking/MotionTracker.swift  # 60Hz AVFoundation + 最適化Visionパイプライン
│       ├── Networking/UDPStreamer.swift  # Network.framework (NWConnection) UDP送信
│       ├── Views/CameraPreviewView.swift # ハードウェアプレビュー + Canvasオーバーレイ
│       ├── Views/ContentView.swift       # 操作UI・省電力モード・キャリブレーション
│       └── Info.plist                    # カメラ / ローカルネットワーク権限設定
└── pc_receiver/
    ├── mocap_receiver.py             # PC側UDP受信ライブラリ ＆ リアルタイム監視CLI（標準ライブラリのみ）
    ├── game_input_example.py         # ゲーム入力軸への変換サンプル（デッドゾーン・トリガー付き）
    └── test_mocap_pipeline.py        # 通信・スキーマ・60Hz受信の自動テスト
```

---

## 60Hz動作＆軽量化のための最適化設計

1. **低解像度 60fps カメラフォーマットの自動選択**
   - `AVCaptureDevice.Format` から **60fps対応かつ最小解像度（例: 640×480@60Hz / 1280×720@60Hz）** を自動選択します。Visionは内部で縮小処理を行うため、4K/1080p撮影を避けることでメモリ帯域と発熱を大幅に削減します。
   - 手ぶれ補正（`preferredVideoStabilizationMode = .off`）を無効化し、1〜3フレームの遅延を除去しています。
   - `alwaysDiscardsLateVideoFrames = true` により、処理が詰まってもフレームが滞留して遅延が増えるのを防ぎます。

2. **推論頻度の最適化プリセット（カメラは常時60Hz）**
   - **バランス（推奨・デフォルト）**: 偶数フレームで「手（30Hz）」、奇数フレームで「顔（30Hz）」を**交互推論**。1フレームあたり1モデルのみ実行するためピーク負荷を半減させつつ、UDPパケットは60Hzで最新状態を送信できます。
   - **省電力**: 手 20Hz / 顔 15Hz に間引き、長時間プレイでもサーマルスロットリングを抑えます。
   - **フル60Hz**: 毎フレーム顔と手を同時実行（最高応答・高負荷）。

3. **モデル負荷とメモリ確保の削減**
   - 顔の向き取得には重いランドマーク検出ではなく、軽量な `VNDetectFaceRectanglesRequest`（Revision 3: `yaw`/`pitch`/`roll` 出力対応）を使用。
   - 手の検出では21関節すべての辞書生成を避け、必要な7関節（手首・中指付け根・指先）のみを直接参照。片手モード（`maxHands = 1`）にも切替可能。
   - Visionリクエストと `JSONEncoder` インスタンスを再利用し、毎フレームの確保を抑制。
   - 画面UI更新は20Hzに間引き、さらに「**画面OFF（省電力モード）**」でカメラプレビュー描画を停止したまま送信継続できます。
   - **自動サーマル制御**: `ProcessInfo.thermalState` が `.serious` / `.critical` になると自動でプリセットを下げてフレーム落ちを防ぎます。

4. **One Euro Filter & 正面キャリブレーション**
   - 静止時のブレを抑えつつ素早い動きには遅延なく追従する One Euro Filter を内蔵（設定からON/OFF可）。
   - スマホを机に斜めに置いた場合でも「**正面基準**」ボタン1タップで現在の顔の向きを `(0°, 0°, 0°)` にゼロ補正できます（長押しメニューからリセット可）。

---

## UDP JSON パケット仕様

1パケットあたり約 **260〜380バイト**（単一UDPデータグラム・MTU未満で断片化なし）のコンパクトJSONを送信します。

```json
{
  "v": 1,
  "seq": 1024,
  "ts": 1734832000.1234,
  "fps": 60.0,
  "face": {
    "detected": true,
    "yaw": 12.4,
    "pitch": -5.2,
    "roll": 1.8,
    "x": 0.512,
    "y": 0.431,
    "size": 0.285,
    "conf": 0.98
  },
  "hands": [
    {
      "side": "right",
      "x": 0.724,
      "y": 0.612,
      "wrist_x": 0.71,
      "wrist_y": 0.745,
      "size": 0.142,
      "pinch": 0.18,
      "openness": 0.85,
      "conf": 0.94
    }
  ]
}
```

### 座標・角度の定義
- **画面座標 (`x`, `y`, `wrist_x`, `wrist_y`)**: `[0.0, 1.0]` 正規化座標。左上が `(0, 0)`、右下が `(1, 1)`。フロントカメラ使用時はデフォルトで左右ミラー済み（右に手を動かすと `x` が増加）。
- **顔の向き (`yaw`, `pitch`, `roll`)**: 度数法（deg）、キャリブレーション後の相対角度。
  - `yaw`: `+` 右向き / `-` 左向き
  - `pitch`: `+` 上向き / `-` 下向き
  - `roll`: `+` 右傾き（時計回り） / `-` 左傾き
- **手のジェスチャー値**:
  - `size`: 手首〜中指付け根の距離（カメラとの近さ・疑似Z軸に利用可能）
  - `pinch`: `0.0`（開）〜 `1.0`（親指と人差し指をつまんだ状態）
  - `openness`: `0.0`（グー）〜 `1.0`（パー）

---

## セットアップ＆使い方

### 1. iOSアプリをiPhoneにビルド・インストール（Mac + Xcode）
1. `ios/MocapStreamer.xcodeproj` を Xcode 15以降で開きます。
2. Target `MocapStreamer` → **Signing & Capabilities** で自身の Apple ID（Team）を選択し、必要なら Bundle Identifier をユニークなもの（例: `com.yourname.mocapstreamer`）に変更します。
3. 実機の iPhone（iOS 16.0以降）をUSB接続して **Run (⌘R)** でビルド＆インストールします。
   - ※ シミュレータにはカメラがないため実機での実行が必要です。
   - 初回起動時に **カメラ** と **ローカルネットワーク** の許可ダイアログが出るので「許可」してください。

### 2. PC側で受信テストを実行（Python 3.10+・外部パッケージ不要）
iPhoneとPCを**同じWi-Fi（LAN）**に接続し、PC側で以下を実行します：

```bash
cd pc_receiver
python3 mocap_receiver.py --port 9000
```

起動時に表示される `iPhone入力用IP`（例: `192.168.1.10`）とポート `9000` を iPhoneアプリに入力し、「**PCへUDP送信開始**」をタップします。

> **Windows ファイアウォールの注意**: 初回実行時に受信が届かない場合は、Windows Defender ファイアウォールで UDP ポート `9000`（プライベートネットワーク）の受信を許可してください。

### 3. 自分のPythonゲームに組み込む例

```python
from mocap_receiver import MocapReceiver
from game_input_example import GameControlMapper

mapper = GameControlMapper()

with MocapReceiver(port=9000) as rx:
    while True:
        frame = rx.latest(max_age_sec=0.5)
        ctrl = mapper.map_frame(frame)
        # ctrl.look_x, ctrl.look_y, ctrl.lean (-1.0 ~ +1.0)
        # ctrl.aim_x, ctrl.aim_y (-1.0 ~ +1.0)
        # ctrl.pinch_right, ctrl.fist_right (bool)
```
