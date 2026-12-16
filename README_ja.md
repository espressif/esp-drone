
## ESP-Drone

* [English Version](./README.md)
* [中文](./README_cn.md)

[![Build project](https://github.com/espressif/esp-drone/actions/workflows/build_project.yml/badge.svg)](https://github.com/espressif/esp-drone/actions/workflows/build_project.yml)

### はじめに

**ESP-Drone** は、Espressif SoC 向けのオープンソースのドローンソリューションです。飛行用ハードウェアは、**Wi-Fi** 経由でモバイルアプリやゲームパッドから操作できます。ESP-Drone は**シンプルなハードウェア**と拡張性の高いアーキテクチャを備えており、**STEAM 教育**やプロトタイピングに適しています。フライトコントロールのコアは **Crazyflie** オープンソースプロジェクトから派生したもので、GPL-3.0 でライセンスされています。

> サポートされている ESP-IDF ブランチは [release/v5.5](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32s2/get-started/index.html) と `release/v6.1` のみです。ESP32-S31 には 6.1 のプレビューターゲットが必要です。ESP32-P4 は現在、無線を使用しない診断用プロファイルを使用しており、P4/S31 の飛行用ハードウェアには引き続きボード固有のピン配置と検証が必要です。

![ESP-Drone](./docs/_static/espdrone_s2_v1_2_2.png)

詳しくは、以下のセクションをご覧ください:
* **はじめに**: [Getting Started](https://docs.espressif.com/projects/espressif-esp-drone/zh_CN/latest/gettingstarted.html)
* **ハードウェア回路図**：[Hardware](https://docs.espressif.com/projects/espressif-esp-drone/zh_CN/latest/_static/ESP32_S2_Drone_V1_2/SCH_Mainboard_ESP32_S2_Drone_V1_2.pdf)
* **iOS アプリのソースコード**: [ESP-Drone-iOS](https://github.com/EspressifApps/ESP-Drone-iOS)
* **Android アプリのソースコード**: [ESP-Drone-Android](https://github.com/EspressifApps/ESP-Drone-Android)

### 機能

1. 自動安定モード（Stabilize Mode）
2. 高度維持モード（Height-hold Mode）
3. 位置維持モード（Position-hold Mode）
4. アプリによる操作
5. cfclient に対応。https://github.com/leeebo/crazyflie-clients-python をご覧ください
6. ESP-NOW を介した ESP-BOX-3 のジョイスティックによる操作

注: 高度維持モード／位置維持モードを使用するには、拡張ボードが必要です。詳しくは、ハードウェアリファレンスをご覧ください。

### サードパーティの著作権で保護されたコード

以下のライセンスのもとで、追加のサードパーティの著作権で保護されたコードが含まれています。

| コンポーネント | ライセンス | 出典 |コミット ID |
| :---:  | :---: | :---: |:---: |
| core/crazyflie | GPL3.0  |[Crazyflie](https://github.com/bitcraze/crazyflie-firmware/tree/2021.01) |tag_2021_01 b448553|
| lib/dsp_lib |  | [esp32-lin](https://github.com/whyengineer/esp32-lin/tree/master/components/dsp_lib) |6fa39f4c|

### サポートポリシー

2022 年 12 月以降、本プロジェクトのサポートは限定的となりますが、プルリクエストは引き続き歓迎します！

### 謝辞

1. 素晴らしい [Crazyflie プロジェクト](https://www.bitcraze.io/)を開発した Bitcraze に感謝します。
2. 強力な [ESP-IDF フレームワーク](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s2/get-started/index.html)を提供する Espressif に感謝します。
3. 便利な [ESP-DSP ライブラリ](https://github.com/whyengineer/esp32-lin/tree/master/components/dsp_lib)を開発した WhyEngineer に感謝します。
