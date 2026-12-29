@echo off
chcp 65001 >nul
cd /d "%~dp0"

where python >nul 2>nul
if errorlevel 1 (
    echo [ERROR] Python 3.10+ が見つかりませんでした。
    echo https://www.python.org/downloads/windows/ からインストールしてください。
    pause
    exit /b 1
)

python -c "import bleak" >nul 2>nul
if errorlevel 1 (
    echo [INFO] 初回セットアップ: BLE通信ライブラリ (bleak) をインストールします...
    python -m pip install --upgrade bleak
    if errorlevel 1 (
        echo [WARN] bleak のインストールに失敗しました。UDPモードで起動します。
    )
)

echo [INFO] MocapStreamer Mapper を起動します (http://127.0.0.1:8765)
python mapper_app.py
if errorlevel 1 pause
