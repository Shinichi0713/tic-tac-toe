
## 概要

Modbus は、1979年に [Modicon](https://www.se.com/us/en/product-range/574-modbus/)（現 [Schneider Electric](https://www.se.com)）が産業用 PLC の通信のために開発した、**オープンなシリアル通信プロトコル**です。現在は産業機器のデファクトスタンダードとして、インバータ、サーボアンプ、温度調節器、IO モジュールなどで広く使われています。

Modbus は [Modbus Organization](https://www.modbus.org/introduction-to-modbus) によって管理されており、仕様書は無料で入手可能です。

### 1. Modbus の種類

| 種類 | 物理層 | 特徴 |
|------|--------|------|
| **Modbus RTU** | RS-485 / RS-232 | バイナリ形式、CRC16 誤り検出、最も一般的 |
| **Modbus ASCII** | RS-485 / RS-232 | ASCII 文字形式、LRC 誤り検出、現在はほぼ不使用 |
| **Modbus TCP** | Ethernet (TCP/IP) | ヘッダーに MBAP を付加、CRC 不要（TCP 内包） |

産業現場で最も普及しているのは **Modbus RTU（RS-485）** です。

### 2. 通信方式（マスター・スレーブ）

Modbus は**非対称型**の通信です。

```
[マスター (Master)] ←────→ [スレーブ1] [スレーブ2] [スレーブ3]
    (PLC/PC)                ID=1       ID=2       ID=3
```

- **マスター**だけが通信を開始（クエリ送信）
- **スレーブ**は自分の ID に合ったクエリにだけ応答
- 1 本のバスに最大 **31 台（RS-485）** または **247 台（理論上）** を接続

### 3. Modbus RTU のフレーム構成

```
[スレーブID] [ファンクションコード] [データ] [CRC16(2バイト)] [無音区間3.5キャラ]
     1B            1B                N B         2B
```

| フィールド | 役割 |
|-----------|------|
| **スレーブ ID** | 1〜247（0 はブロードキャスト） |
| **ファンクションコード** | 命令種別（読出・書込など） |
| **データ** | レジスタアドレス・値・個数 |
| **CRC16** | 誤り検出符号（Modbus 独自の多項式） |

__代表的なファンクションコード__

| コード | 機能 |
|--------|------|
| 0x01 | コイル（ビット出力）読出 |
| 0x02 | 離散入力読出 |
| 0x03 | ホールディングレジスタ（16bit）読出 |
| 0x04 | インプットレジスタ読出 |
| 0x05 | 単一コイル書込 |
| 0x06 | 単一レジスタ書込 |
| 0x10 | 複数レジスタ書込 |

### 4. Modbus が使われる理由

| 理由 | 説明 |
|------|------|
| **誤り検出能力が高い** | CRC16 はチェックサムや XOR に比べ、バースト誤り（連続ビット反転）を確実に検出 |
| **組込み実装が軽量** | 256 バイトのルックアップテーブル、またはビット演算のみで実装可能 |
| **産業標準との親和性** | サーボドライバ・PLC との連携が容易 |
| **オーバーヘッドが小さい** | 2 バイトのみで強力な誤り検出が可能 |

__Modbus CRC16 の計算式__

```
多項式: x^16 + x^15 + x^2 + 1
初期値: 0xFFFF
```

### 5. 実装例（C言語）

```c
uint16_t modbus_crc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
        }
    }
    return crc;  // LSB first (リトルエンディアン送信)
}
```

### 6. 他の通信プロトコルとの比較

| プロトコル | 速度 | 接続台数 | 特徴 |
|-----------|------|---------|------|
| **Modbus RTU** | 中速 (115.2kbps) | 〜31台 | シンプル、広く普及 |
| **CANopen** | 中速 (1Mbps) | 〜127台 | リアルタイム性高い |
| **EtherCAT** | 高速 (100Mbps) | 多数 | ハードリアルタイム |
| **PROFINET** | 高速 (100Mbps) | 多数 | シーメンスエコシステム |
| **RS-232C** | 低速 | 1:1 | ポイントツーポイントのみ |

## 開発背景

Modbus が開発された背景は、**「世界初の PLC を生んだ企業が、自社製品間の通信をシンプルに接続するために作ったプロトコル」** という点に集約されます。

__歴史的背景：PLC の誕生と Modicon の台頭__

**1968年 — 世界初の PLC 誕生**

General Motors（GM）の自動車製造ラインが、従来のリレー盤による制御に限界を感じていた時代です。配線の変更だけで数日〜数週間かかるリレー制御に代わり、**プログラムで動作を変更できる制御装置**が求められました。

| 年 | 出来事 |
|----|--------|
| 1968 | Dick Morley（ディック・モーリー）が Bedford Associates を設立 |
| 1968 | エンジニアチームが **世界初の PLC「Modicon 084」** を GM 向けに開発 |
| 1969 | Modicon 084 を市販化 |
| 1973 | マイクロプロセッサ搭載の「184」発売 |
| 1975 | 分散制御対応の「284」、連続制御アルゴリズム搭載の「384」発売 |
| **1979** | **Modbus プロトコルを発表** |

**Modicon** という社名は **「MOdular DIgital CONtroller（モジュール型デジタル制御装置）」** の頭文字を取ったものです。詳細は [SCADA Guru - Modicon History](https://scada-guru.com/modicon.php) を参照してください。

__技術的背景：1979年当時の通信環境__

**当時の制約が Modbus の「シンプルさ」を生んだ**

1979年当時の産業用通信には、以下のような厳しい制約がありました。

| 制約 | 具体的状況 | Modbus への影響 |
|------|-----------|----------------|
| **通信速度が極めて低速** | RS-232C の標準速度が **300〜9600 bps** | フレームを極力コンパクトに設計（バイナリ形式） |
| **メモリ・CPU リソースが高価** | PLC の RAM は数 KB 単位 | プロトコルスタックを最小化（レイヤー7のみ定義） |
| **物理層が多様** | RS-232、RS-422、後に RS-485 | 物理層を規定せず、どの媒体でも動作 |
| **ネットワーク概念が未成熟** | インターネットは ARPANET のみ | マスター・スレーブ方式の単純なバス構造 |
| **セキュリティ不要** | 工場内クローズド環境が前提 | 認証・暗号化の仕組みなし |

> 「1979年当時、RS-232 のデータレートは通常 300bps でした。これがプロトコルをコンパクトに設計した理由です。」
> — [SCADA Guru - Modbus Protocol History](https://scada-guru.com/modbus.php)

**なぜ「オープン」にしたのか**

Modicon はもともと自社 PLC 製品間の通信のために Modbus を開発しましたが、**1983年にオープンプロトコルとして公開**しました。これには以下の意図がありました。

- **自社製品の売り上げ促進**：Modbus 対応 PLC を選ぶ顧客が増える
- **エコシステム構築**：他社製センサー・アクチュエータも接続可能にし、PLC の価値を高める
- **ロイヤリティフリー**：誰でも実装でき、ライセンス料不要

__社会的背景：産業自動化の加速__

**1970年代の産業界の課題**

| 課題 | 当時の状況 |
------|-----------|
| **製造ラインの柔軟化** | 多品種少量生産への移行で、機械の動作変更を頻繁に行う必要があった |
| **品質管理の高度化** | 自動車業界で統計的品質管理（SQC）が普及し、データ収集が必要に |
| **省人化・省力化** | オイルショック後、労働コスト削減が急務 |
| **SCADA の萌芽** | 中央監視室から複数の現場機器を監視・制御する需要が生まれた |

Modbus は、これらのニーズに対して **「安価な双絞線1本で、複数の機器をつなぎ、データを読み書きできる」** という解を提供しました。

### その後の展開

| 年 | 出来事 |
|----|--------|
| 1979 | Modicon が Modbus を発表 |
| 1983 | オープンプロトコルとして公開 |
| 1996 | Modbus TCP（Ethernet 版）が登場 |
| 2004 | **Modbus Organization** が設立、Schneider Electric が権利を移譲 |
| 現在 | 産業機器のデファクトスタンダードとして継続使用中 |

2004年に Schneider Electric（Modicon を買収）が [Modbus Organization](https://www.modbus.org/introduction-to-modbus) にプロトコルの権利を移譲したことで、Modbus は**中立的な業界標準**としての地位を確立しました。

## なぜ今も使われ続けるのか

| 理由 | 説明 |
|------|------|
| **実装が容易** | 256 バイトの CRC テーブルと数百行の C コードで動作 |
| **ハードウェア要件が低い** | 8 ビットマイコンでも問題なく動作 |
| **ドキュメントが公開** | 仕様書が無料で入手可能 |
| **エコシステムが巨大** | 世界中の産業機器が対応 |
| **信頼性が実証済み** | 45年以上の実績 |


## 参考文献

- [Modbus Organization - Introduction to Modbus](https://www.modbus.org/introduction-to-modbus)
- [Schneider Electric - Modbus Product Range](https://www.se.com/us/en/product-range/574-modbus/)
- [SCADA Guru - Modicon History](https://scada-guru.com/modicon.php)
- [SCADA Guru - Modbus Protocol History](https://scada-guru.com/modbus.php)
- [Modbus Cloud - Modbus Protocol History](https://www.modbuscloud.com/knowledge-base/modbus-protocol-history)
- [Instrumentation Tools - Modbus](https://instrumentationtools.com/modbus/)
- [Control.com - Why Modbus is Still Around After 40 Years](https://control.com/technical-articles/choosing-an-interface-why-modbus-is-still-around-after-40-years/)
- [Noda Education - Modbus Introduction](https://docs.noda.se/education/modbus/introduction.html)

