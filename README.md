# stackchan-mic

M5Stack 公式 StackChan (CoreS3 / SKU: K151) のカスタムファームウェア。Mac の USB マイクとして働きつつ、かわいいロボットとして振る舞う。コンセプトは「音声入力を、ロボットに話しかける体験にして楽しくする」。機能はモジュール単位で `main/` に追加していく。

## 機能

- **USB UAC マイク** (`main/uac_mic.c`): ES7210 デュアルマイク → **esp-sr AFE (BSSビームフォーミング + ノイズ抑制(WebRTC) + AGC)** → USB Audio Class 2.0。16kHz/16bit/1ch、音声入力向け。ドライバ不要で「システム設定 > サウンド > 入力」に **StackChan** として現れる。Mac の入力音量スライダー ↔ ES7210 アナログゲイン連動、ミュート同期。AFE は常時稼働なので音反応はホストの録音状態に依存しない。`afe_fetch_task` は出力失敗時に必ずディレイを入れる（入れないとそのコアを100%占有して他タスクを餓死させる）
- **顔** (`main/face.c`): 約30fps描画。なめらかな視線・まばたき・表情8種（にっこり・ウインク・ハート目・キラキラ目・びっくり・ねむねむZzz・>＜・通常）。話しかけられると**傾聴モード**（目を大きく見開く・まゆが上がる・目がうるうる・視線を中央にロックして目を合わせる）。急に大きな音がするとびっくり。タッチは**10ms周期の専用タスク**で読み取り、**軽いタップ＝即ミュート / 700ms長押し＝メニュー**（ミュート/うごき/LED のアイコンボタン）。**画面の縦揺れはしない**（頷きはサーボ担当）＝ DMA転送完了を待ってからバッファを切り替えてティアリングを根絶。左上にデバッグHUD（追従状態 / 発話検出 / マイクレベルバー）
- **身体** (`main/body.cpp`): サーボ2軸の首振り。動きは**サーボ内蔵の補間**（WritePosに移動時間を渡す）でなめらか。**静止時はトルクを解放**して、保持トルクのハンチング（微振動＝ガタつき）と電気ノイズ（マイク誤検知）を止める。レパートリーは 見回し・首かしげ・きょとん・のび。話しかけられると「はっ」と顔を上げて聞き、発話の切れ目に相槌（こくこく/首かしげ/ぷるぷるをランダム）。自分のサーボ動作中は発話判定をブロック。ミュート中・録音外は静止
- **RGB LED** (`main/led.c`): ベース部の12個（PY32経由）。ふんわり呼吸する桃色の波 / 話しかけで明るい暖色 / ミュート中は暗い赤の明滅
- **顔追従** (`main/tracker.cpp`): 内蔵カメラ (GC0308, RGB565 320x240) で esp-dl の顔検出（MSR+MNP、オンデバイス推論）を約4fpsで回し、見つけた顔の方へ首を向ける（実機検証済み）。検出はすべてチップ内で完結、画像はどこにも送らない。画面左上の点がトラッカー状態（灰=停止 / 青=顔なし / 緑=顔発見＋ズレ方向バー）

## ハードウェア構成（K151）

- CoreS3 (ESP32-S3, 16MB Flash / 8MB PSRAM) / ES7210 デュアルマイク / ILI9342C 320x240 + FT6336U タッチ / GC0308 カメラ
- サーボ: Feetech SCS バスサーボ ×2 — **UART1, 1Mbps, TX=GPIO6 / RX=GPIO7**。ID1=ヨー (zero raw 460)、ID2=ピッチ (zero raw 620)。1step=0.3125°
- ベース部 PY32 I/O エキスパンダ (**I2C 0x6F**): pin0=サーボ電源、pin13+レジスタ0x24/0x30=RGB LED。起動が遅いのでリトライ必須
- 参考: [m5stack/StackChan](https://github.com/m5stack/StackChan)（公式FW, ESP-IDF）/ [m5stack/StackChan-BSP](https://github.com/m5stack/StackChan-BSP)。`main/drivers/scservo/` は StackChan-BSP の FTServo_Arduino（純ESP-IDF実装）のコピー

## ビルドと書き込み

```bash
source ~/src/github.com/espressif/esp-idf/export.sh   # ESP-IDF v5.4
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/cu.usbmodem* flash
```

## 注意

- UAC 動作中は USB-Serial-JTAG コンソールが使えない（USB PHY を OTG が占有）。再書き込みは RST ボタン3秒長押し（LED 緑＝ダウンロードモード）
- ダウンロードモードは**電源を完全に切るまでラッチされる**。書き込み後は電源オフ→オンで通常起動させること
- USB-C to C ケーブルは認識しないことがある。付属の USB-A to C を使う
- `managed_components/` に手パッチあり（再取得したら再パッチ。各 CHECKSUMS.json は削除済み）:
  - `espressif__m5stack_core_s3_noglib/src/bsp_display.c`: `lv_indev_t` 宣言が noglib ガード外にある上流バグ → ガード内へ移動
  - `espressif__usb_device_uac/usb_device_uac.c`: マイク側 Feature Unit の get/set 要求が未処理で Mac に入力音量スライダーが出ない → SPK と同様に処理
  - `espressif__usb_device_uac/tusb/usb_descriptors.c`: インターフェース文字列 "usb uac" / "microphone" → "StackChan"
- ピッチサーボは可動端でストールすると壊れる。`body.cpp` は raw 640〜760 の安全範囲にクランプ
- パーティションはカスタム（`partitions.csv`、app 8MB。顔検出モデルをバイナリに埋め込むため）
- カメラは Kconfig の明示有効化が必須: `CONFIG_CAMERA_GC0308=y` + `CONFIG_CAMERA_GC0308_DVP_RGB565_BE_320X240_20FPS=y`（デフォルトFMTにも設定）。GC0308 の RGB565 は**ビッグエンディアン**（esp-dl 側は `DL_IMAGE_PIX_TYPE_RGB565BE`）
- 顔追従の首の回転方向 (`TRACK_YAW_SIGN` / `TRACK_PITCH_SIGN` in body.cpp) はカメラの取り付け向き依存。現行の符号で実機OKを確認済み
- 出荷時ファームウェア (XiaoZhi) へ戻すには M5Burner で StackChan を検索して Burn

## 今後の候補

- 表情・モーションのさらなる追加、音楽に合わせたダンス
- スピーカー (AW88298) でのおしゃべり・効果音
