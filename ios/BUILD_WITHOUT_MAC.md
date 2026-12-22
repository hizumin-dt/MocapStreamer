# Macなしで iOS アプリをビルド・インストールする手順（GitHub Actions + Sideloadly）

GitHub Actions のクラウド Mac（`macos-latest`）を使って未署名 `.ipa` を自動生成し、Windows PC から **Sideloadly** で iPhone にインストールする手順です。

---

## 1. GitHub リポジトリにアップロード
1. GitHub で新しいリポジトリを作成します（Public でも Private でもOK）。
2. この `MocapStreamer` フォルダ一式を push します。
   - `.github/workflows/build-ios.yml` が含まれていることを確認してください。

## 2. クラウド Mac で `.ipa` をビルド
1. GitHub リポジトリ上部の **Actions** タブを開きます。
2. 左側の **Build iOS IPA (Unsigned)** を選択します。
3. **Run workflow** を押すと、`macos-latest` 上で自動ビルドが始まります（初回は 2〜5 分程度）。
4. 完了したら、その実行結果ページの下部にある **Artifacts** から `MocapStreamer-unsigned-ipa` をダウンロードし、中の `MocapStreamer-unsigned.ipa` を取り出します。

## 3. Windows から iPhone へインストール（Sideloadly）
1. Windows に [Sideloadly](https://sideloadly.io/) と（未導入なら）iTunes / iCloud をインストールします。
2. iPhone を USB ケーブルで PC に接続し、iPhone 側で「このコンピュータを信頼」をタップします。
3. Sideloadly を開き、ダウンロードした `MocapStreamer-unsigned.ipa` をドラッグ＆ドロップします。
4. 自分の **Apple ID** を入力して **Start** を押すと、署名して iPhone にインストールされます。

## 4. 初回起動時の設定（iPhone側）
1. **設定 → 一般 → VPNとデバイス管理** → 自分の Apple ID を選択して「信頼」をタップします。
2. （iOS 16以降）**設定 → プライバシーとセキュリティ → デベロッパモード** をオンにして再起動します。
3. アプリ起動時に **カメラ** と **ローカルネットワーク** の許可をオンにします。

> **有効期限について**
> - 無料の Apple ID で署名した場合、**7日ごとに再インストール（更新）** が必要です。Sideloadly の「Auto-refresh」機能を有効にすると、同じ Wi-Fi 上で自動更新できます。
