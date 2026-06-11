# my-stackchan

M5Stack 公式 StackChan (CoreS3 / SKU: K151) のカスタムファームウェア。機能をモジュール単位で追加していく。

## 機能

- **USB UAC マイク** (`main/uac_mic.c`): ES7210 デュアルマイクの音声を USB Audio Class 2.0 デバイスとして Mac に提供。ドライバ不要で「システム設定 > サウンド > 入力」に **StackChan** として現れる。48kHz / 16-bit / 1ch。Mac の入力音量スライダー ↔ ES7210 アナログゲイン (0〜37.5dB) 連動、ミュート連動
- **顔** (`main/face.c`): クリーム背景のかわいい顔を約30fpsで描画。呼吸の上下、なめらかな視線移動・まばたき、たまににこにこ。話しかけられると目を見開いて正面を見る。**画面タップでマイクのミュートをトグル**（ミュート中: 閉じ目＋むっ口＋赤バッジ、Mac側のミュート操作とも同期）
- **身体** (`main/body.cpp`): サーボ2軸の首振り。アイドル時はゆっくり左右・上下を見回す。話しかけられると正面を向いてこくこくうなずく

音への反応は「Mac側で何かが StackChan マイクを使っている（録音している）間」だけ動く（USBオーディオはホストが読まないと音声が流れない）。

## ハードウェア構成（K151）

- CoreS3 (ESP32-S3) / ES7210 デュアルマイク / ILI9342C 320x240 + FT6336U タッチ
- サーボ: Feetech SCS バスサーボ ×2 — **UART1, 1Mbps, TX=GPIO6 / RX=GPIO7**。ID1=ヨー (zero raw 460)、ID2=ピッチ (zero raw 620)。1step=0.3125°
- サーボ電源: ベース部 PY32 I/O エキスパンダ (**I2C 0x6F**) の pin0 を出力High（PY32は起動が遅いのでリトライ必須）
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
- `managed_components/` に手パッチあり（再取得したら再パッチ。CHECKSUMS.json は削除済み）:
  - `espressif__m5stack_core_s3_noglib/src/bsp_display.c`: `lv_indev_t` 宣言が noglib ガード外にある上流バグ → ガード内へ移動
  - `espressif__usb_device_uac/usb_device_uac.c`: マイク側 Feature Unit (entity 0x12) の get/set 要求が未処理で Mac に入力音量スライダーが出ない → SPK と同様に処理
  - `espressif__usb_device_uac/tusb/usb_descriptors.c`: インターフェース文字列 "usb uac" / "microphone" → "StackChan"
- ピッチサーボは可動端でストールすると壊れる。`body.cpp` は raw 640〜760 の安全範囲にクランプ
- 出荷時ファームウェア (XiaoZhi) へ戻すには M5Burner で StackChan を検索して Burn

## 今後の候補

- マイク音声処理: esp-sr AFE (NS / AGC / BSS ビームフォーミング、16kHz)
- 画面メニュー（タッチUI拡張）、RGB LED、表情の追加
