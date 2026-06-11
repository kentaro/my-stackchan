# my-stackchan

M5Stack 公式 StackChan (CoreS3 / SKU: K151) のカスタムファームウェア。機能をモジュール単位で追加していく。

## 機能

- **USB UAC マイク** (`main/uac_mic.c`): ES7210 デュアルマイクの音声を USB Audio Class 2.0 デバイスとして Mac に提供する。ドライバ不要で「システム設定 > サウンド > 入力」に `usb uac` として現れる。48kHz / 16-bit / 1ch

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
- `managed_components/espressif__m5stack_core_s3_noglib/src/bsp_display.c` に手パッチあり（`lv_indev_t` 宣言が noglib ガード外にある上流バグ。`#if (BSP_CONFIG_NO_GRAPHIC_LIB == 0)` 内へ移動）。コンポーネントを再取得したら再パッチが必要
- 出荷時ファームウェア (XiaoZhi) へ戻すには M5Burner で StackChan を検索して Burn

## 今後

- マイクの音声処理: esp-sr AFE (NS / AGC / BSS ビームフォーミング、16kHz)
- ロボット機能: 顔表示・サーボ・センサー等
