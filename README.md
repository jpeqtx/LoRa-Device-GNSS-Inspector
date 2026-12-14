# LoRa-Device-GNSS-Inspector

USB接続したLoRaデバイス等のGNSSチップと、みちびき（QZSS）L1S信号への対応の有無を、伝聞ではなく機器自身の応答から判別するツールです。

受信そのものが目的ではありません。接続した機器がL1Sに対応しているか否かを、外部接続して確かめることが目的です。

## 機能

- COMポートを自動で見つけ、接続機器を自動判別します。引数は不要です
- Meshtasticファームウェアの機器は、シリアルAPIで機器名（HardwareModel）とファームウェア版数を取得し、搭載チップ対応表と照合します
- コマンドライン式コンソールを持つ機器（Bruce等）は、`help`、`version`、`info`等の読み取り専用照会で機器名を特定します。設定変更・送信・再起動を起こすコマンドは送りません
- GNSSモジュールへ直接つないだ場合は、NMEA／UBX／CASICの応答からチップを特定します（u-bloxはMON-VER照会、CASIC系は`$PCAS06,0`照会と`$GPTXT`の版数応答など）
- 無応答のESP32-S3／ESP32-C6機器は、ROMブートローダのチップ識別で機種を判別し、RAM UART Bridgeを自動起動して内蔵・接続GNSSへ直接問い合わせます。Flashへの書き込みは行いません。機器をリセットすれば元のファームウェアに戻ります
- USB接続から実行結果表示まで、すべてウィンドウUIで行います。接続機器の一覧、判別の実行、進行状況、操作説明（リセットボタンを押す案内と残り秒数、ブリッジ起動時の説明、等級の意味等）、結果がウィンドウ内に表示されます。コンソールを見る必要はありません
- 判定結果は結論を先頭に表示し、生ログを`gnss_inspector_日時.log`へ保存します

## 必要なもの

- Python 3（Windowsの場合はpython.org版と`py`ランチャーの導入を推奨します。Microsoft Store版のスタブでは動きません）
- pyserial（導入は下記のコマンド）
- 対象機器とPCをつなぐUSBケーブル（データ通信対応のもの。充電専用ケーブルでは認識しません）
- 対象機器（LoRaデバイス、GNSSモジュール等）

pyserialの導入:

```powershell
py -m pip install pyserial
```

## 使い方

### 基本の実行方法

機器をUSBで接続し、引数なしで実行します。ウィンドウが開きます。

```powershell
py gnss_inspector.py
```

`gnss_inspector.py`を置いたフォルダで実行してください。別のフォルダから実行する場合は、置いた場所に合わせてパスを指定してください。

ウィンドウ内では次の順に操作します。

1. 「USB接続機器の一覧」に接続中の機器が出ます。出ない場合や機器を繋ぎ替えた場合は「再検出」を押してください（接続の変化は自動でも検出します）
2. 機器を選んで「判別を実行」を押します。選ばずに実行すると接続中の全機器を順に判別します
3. 進行状況（接続中、照会中、ブリッジ起動中等）と案内がウィンドウ内に表示されます。無応答時にリセットボタンを押す案内が出たら、残り秒数の表示に従って機器のリセットボタンを1回押してください
4. 結果（判定・等級、機器名、チップ、根拠、詳細）がウィンドウ内に表示されます。「結果をコピー」で結果をコピーできます
5. 操作説明はウィンドウ下部の「操作説明を開く」でいつでも読めます（繋ぎ方、リセットの案内、RAM UART Bridgeの説明とt-miuraさんへの謝辞、等級A〜Eの意味、機器ごとの注意）

接続機器に応じて、Meshtastic API特定、コンソール照会、GNSS直接照会、RAM UART Bridge起動のいずれかを自動で選びます。利用者が方式を指定する必要はありません。コンソール表示も併せて出ますが、コンソールを見なくてもウィンドウだけで完結します。

ウィンドウを出さずコンソールのみで実行する場合は `--no-window` を付けます。ウィンドウが使えない環境では、自動でコンソールのみの実行になります。

```powershell
py gnss_inspector.py --no-window
```

### 機器ごとの手順

#### Meshtasticファームウェアの機器（T1000-E、T-Echo、Unit C6L等）

1. 機器をUSBで接続します
2. 引数なしで実行し、ウィンドウの一覧から機器を選んで「判別を実行」を押します
3. MeshtasticシリアルAPIで機器名とファームウェア版数を取得し、搭載チップ対応表で判定します

Meshtastic機器をUSB接続してもGNSSモジュール自体はUSBへ露出しないため、特定は機器名から搭載チップを引く方式です。GNSSプローブ結果がログに含まれる場合は、その結果も照合に使います。

#### Cardputer ADV＋Cap LoRa-1262

1. Cap LoRa-1262を装着したCardputer ADVをUSBで接続します
2. 引数なしで実行し、ウィンドウの一覧から機器を選んで「判別を実行」を押します
3. 機器が無応答の場合、チップ識別（ESP32-S3）からCardputer ADVと判別し、RAM UART Bridgeを自動起動します
4. ブリッジ経由でCap内蔵GNSSへ直接問い合わせ、版数応答（例: `$GPTXT,01,01,02,SW=URANUS6,V6.3.2.0`）からチップを特定します

ブリッジはRAM上で実行されるため、Flashは書き換わりません。判別が終わったら機器をリセットすれば、元のファームウェアに戻ります。

#### StickS3等のコンソール機器

1. 機器をUSBで接続します
2. 引数なしで実行し、ウィンドウの一覧から機器を選んで「判別を実行」を押します
3. Meshtastic APIで特定できず、応答にコンソールの痕跡がある場合は、`help`等の読み取り専用照会を送ります
4. 応答文から機器名とGNSS関連の情報を拾い、判定へつなげます。応答文は画面に表示されます

Meshtasticファームウェアの場合も、同じ引数なし実行でAPI特定へ進みます。どちらのファームウェアでも手順は変わりません。

#### 無応答の場合

最初のボーレートで応答がない場合は、ウィンドウ内に「機器のリセットボタンを押してください」と残り秒数を表示して待ちます。案内に従って機器のリセットボタンを1回押してください。

リセットでUSBが切断されCOMポートが消えた場合は、再出現を待ち、シリアル番号、VID:PID、新規ポートの順で追随して開き直します。COM番号が変わっても、実行し直す必要はありません。15秒待っても応答が取れない場合は、例外で落ちるのではなく「特定できず」と表示して終了します。

### 出力の読み方

出力は結論を先頭に置く形です。主な項目は次のとおりです。

- **判定**: 1行目に結論が出ます。例: 「判定: L1S対応あり（条件付き） [等級B]」
- **機器名**: USB記述子から取得できた場合はその名前、取得できない場合は「不明」と表示します。Meshtastic APIやコンソール応答で特定できた場合は、その機器名とファームウェア版数も表示します
- **チップ**: 特定できたGNSSチップ名です。未収録のチップは推測で判定せず、「判定保留」と明示します
- **特定方法**: Meshtastic API、コンソール応答、GNSS直接照会のいずれで特定したかを表示します
- **対応信号**: チップが対応する信号の一覧です（GPS、QZSS、GLONASS、Galileo、BeiDou、SBAS等）
- **条件・出力経路**: L1S受信に必要な条件です。例: GNSS内部ファームウェアの更新、バイナリプロトコルの生出力、復号ソフトの用意など
- **生ログ保存**: 機器とのやり取りを`gnss_inspector_日時.log`へ保存し、ファイル名とバイト数を表示します

判定等級は次の5段階です。

- 等級A：L1S対応あり。この機器自身の応答でL1S受信の痕跡・受信の仕組みを確認した場合のみ
- 等級B：L1S対応あり（条件付き）。GNSS内部ファームウェアの更新や、復号ソフトの用意などが必要です
- 等級C：仕様上はL1S対応だが、未検証
- 等級D：L1S対応なし
- 等級E：判定不能。理由を表示します

判定は、チップの信号対応、生データ出力の経路、ホスト側への露出、実捕捉確認の組み合わせで行います。資料間で食い違う場合は不一致として記録し、不明を対応なしに倒しません。

**判定根拠の方針（伝聞は禁止）**：判定は、機器自身の応答と一次資料（メーカーのデータシート、公式製品リスト、開発者自身の公開情報）のみに基づきます。第三者の受信報告（コミュニティの実績等）は判定根拠に使わず、それだけでは等級Aとしません。等級Aは、この機器自身の応答にL1S受信の痕跡・受信の仕組みが確認できた場合（実機の痕跡）に限ります。チップ対応表の等級は一次資料で裏付けられる範囲とし、結果表示には「根拠の種類」を明示します。

## 対応機器と実機確認（2026年12月14日）

| 機器 | 機器自体のGNSS | 接続モジュールのGNSS | 判定 |
| --- | --- | --- | --- |
| M5Stack Cardputer ADV＋Cap LoRa-1262 | 本体には内蔵なし。Cap LoRa-1262にAT6668内蔵 | — | 等級B（Cap内蔵GNSSの判定。Launcher稼働中でもブリッジ経由でAT6668と判別、2026年12月14日確認） |
| Seeed SenseCAP T1000-E | AG3335系内蔵 | — | 等級B（この個体のL1S受信痕跡は未確認。第三者の受信報告は判定根拠に使わないため、一次資料に基づく等級B） |
| LilyGo T-Echo | L76K内蔵 | — | 等級D |
| M5Stack StickS3 | 内蔵なし | 接続なし | 等級E（GNSS自体が無いため判定不能） |
| M5Stack Unit C6L | 内蔵なし | 接続されていたGNSSモジュールはL76K | 等級D（接続モジュールの判定であり、Unit C6L自体の判定ではない） |
| Sony SPRESENSE（災危通報受信機） | 内蔵GNSS（チップ名は応答から特定できず） | — | 等級A |
| LilyGO T-Deck Plus（M10搭載ロット） | 内蔵GNSS（チップ名は応答から特定できず） | — | 等級A（ログにL1S受信の痕跡あり。2026年12月14日確認、ファームウェア2.8.4.367b9dc） |
| LilyGO T-LoRa Pager | MIA-M10Q内蔵 | — | 等級A（チップ対応表では等級Bだが、ログにL1S受信の痕跡があり、この個体の受信実績として等級A。2026年12月14日確認） |

T-Deck／T-Deck Plus、T-LoRa Pager等も、Meshtastic APIの機器特定から判定できます。ただしT-Deck系は搭載GNSSがロットで異なる（MIA-M10Q搭載ロットとL76K搭載ロット）ため、機器名だけでは確定できない場合があり、その旨を表示します。その場合でも、ログにL1S受信の痕跡があれば、その個体の受信実績として等級Aと判定します（チップ名は推測で埋めず「特定できず」と表示します）。痕跡が無くチップも確認できない場合は等級E、GNSSプローブ結果でMIA-M10Qと確認できれば等級B、L76Kと確認できれば等級Dです。チップが確認できている場合も、実際に受信している個体はチップ対応表の等級より実受信の痕跡を優先し、等級Aと判定します（T-LoRa Pagerで確認）。

SPRESENSEは2026年12月14日に本ツールで実機判別実験を行いました。USB-UARTブリッジ接続でコンソール照会（help／status／show）を行い、衛星状態にQZSS-L1Sの項目とL1Sフレーム受信状態の表示があることから、「L1S対応あり（受信・復号の仕組みを応答で確認）［等級A］」と判定しました。チップ名は機器の応答からは取れなかったため、「チップ: 特定できず」と明示しています。下の一覧でSPRESENSE内蔵GNSS（CXD5602）が等級Aとなっているのは、災危通報受信機としての運用実績に基づくチップ自体の判定です。

## 検出できるチップ・機器・検出方法の一覧

収録データはチップ101件、機器25件です（2026年12月14日時点）。チップ一覧の等級は、そのチップ自体のL1S判定です。SPRESENSE内蔵GNSS（CXD5602）の等級Aは運用実績に基づくチップ判定であり、本ツールでのSPRESENSE実機判別実験も2026年12月14日に実施済みです（上の実機確認表を参照）。実際に検出できるかどうかは、機器の応答が取れるか、搭載チップ対応表に載っているかによります。未収録のチップは推測で判定せず、「判定保留」と表示して生ログを保存します。

### 検出方法の一覧

| 検出方法 | 対象 | 分かること |
| --- | --- | --- |
| MeshtasticシリアルAPI | Meshtasticファームウェアの機器（T1000-E、T-Echo、Unit C6L等） | 機器名（HardwareModel番号）、ファームウェア版数。機器名から搭載チップ対応表を引いて判定します。GNSSプローブ結果がログにあれば、そのチップ名も照合します |
| コンソール照会 | コマンドライン式コンソールを持つ機器（Bruce等） | `help`、`version`、`info`等の読み取り専用照会への応答文から、機器名、ファームウェア名、GNSS関連の記載を拾います |
| NMEA解析 | GNSSモジュールへ直接接続した場合、ブリッジ経由の場合 | トーカーとGSV文から、受信している衛星系（GPS、QZSS、GLONASS、Galileo、BeiDou等）を確認します |
| UBX MON-VER照会 | u-blox系モジュール | ソフトウェア版数とハードウェア版数から、u-bloxの世代と機種を特定します |
| CASIC照会 | CASIC系モジュール（AT6668、AT6558等） | `$PCAS06,0`照会への応答と`$GPTXT`の`IC=`／`SW=`行からチップを特定します。例: `SW=URANUS6`はAT6668世代、`SW=URANUS5`はAT6558世代です |
| RAM UART Bridge経由 | 無応答のCardputer ADV、Unit C6L | ROMブートローダのチップ識別で機種を判別し、RAM UART Bridgeを自動起動して、内蔵・接続GNSSへ直接問い合わせます。Flashは書き換えません |
| USB記述子の取得 | USB接続したすべての機器 | 機器名、製造者、VID:PID、シリアル番号を取得します。取得できない項目は「不明」と表示します |
| 無応答時のリセット待ち | 起動直後や無応答の機器 | リセットボタンを押す案内を表示して15秒待ち、COM番号が変わっても追随して開き直します |

### 検出できる機器一覧

| 機器 | HardwareModel番号 | 搭載チップ | 等級 |
| --- | --- | --- | --- |
| Sony Xperia 1 (SO-03L / SOV40 / 802SO / J9110) | — | Qualcomm Snapdragon 855 integrated GNSS | D |
| Sony SPRESENSE main board | — | Sony Semiconductor Solutions CXD5602 internal GNSS (SPRESENSE main board) | A |
| SPRESENSE GNSS add-on board | — | Sony Semiconductor Solutions CXD5610GF (SPRESENSE GNSS add-on board) | B |
| LilyGO T-Deck Plus (u-blox variant) | — | u-blox MIA-M10Q | B |
| LilyGO T-Deck Plus (L76K variant) | — | Quectel L76K (AT6558R / CASIC) | D |
| LilyGO T-LoRa Pager | 103 | u-blox MIA-M10Q | B |
| LilyGO T-Beam SUPREME (MAX-M10S variant) | — | u-blox MAX-M10S | B |
| Seeed T1000-E | 71 | Airoha (MediaTek group) AG3335A / AG3335M family | B |
| LilyGO T-Echo | 7 | Quectel L76K (AT6558R / CASIC) | D |
| Seeed Wio Tracker L1 | — | Quectel L76K (AT6558R / CASIC) | D |
| motorola razr 60 Ultra | — | 未確認 | E |
| M5Stack GPS Unit v1.1 (M5STACK-U032-V11) | — | CASIC (Zhongke Micro) AT6668 | B |
| M5Stack Cap LoRa-1262 (M5STACK-U214) | — | CASIC (Zhongke Micro) AT6668 | B |
| Heltec Wireless Tracker V1.1 / V2, Heltec T096 | 48 | Unicorecomm UC6580 | E |
| RAK WisMesh Tag | 105 | CASIC (Zhongke Micro) AT6558 / AT6558R (ATGM336H modules) | E |
| MeshPager X2 | — | Airoha (MediaTek group) AG3335A / AG3335M family | B |
| Heltec T114 | 69 | Quectel L76K (AT6558R / CASIC) | D |
| LilyGO T-Beam V1.1 | — | u-blox NEO-6M | E |
| M5Stack Cardputer ADV + Cap LoRa-1262 | 112 | CASIC (Zhongke Micro) AT6668 | B |
| M5Stack StickS3 (MeshStick 1262) | 121 | 未確認 | E |
| LilyGO T-Deck / T-Deck Plus | 50 | 未確認 | E |
| LilyGO T-Watch Ultra | 114 | 未確認 | E |
| M5Stack Unit C6L | 111 | 未確認 | E |
| Heltec Wireless Tracker V2 | 113 | Unicorecomm UC6580 | E |
| RAK4631 | 9 | 未確認 | E |

HardwareModel番号はMeshtasticの機器番号です。番号のない機器は、GNSS直接照会やコンソール照会など、別の方法で特定します。搭載チップが「未確認」の機器は、機器名が分かってもチップ対応が未確認である旨を表示し、推測で埋めません。

### 検出できるチップ一覧（全101件）

<details>
<summary>等級A：L1S対応あり（自らの運用・機器応答で確認）（1件）</summary>

| チップ | メーカー | 国 | L1S判定 |
| --- | --- | --- | --- |
| CXD5602 internal GNSS (SPRESENSE main board) | Sony Semiconductor Solutions | 日本 | 等級A（L1S対応あり（受信・復号の実績あり）） |

</details>

<details>
<summary>等級B：L1S対応あり（条件付き）（19件）</summary>

| チップ | メーカー | 国 | L1S判定 |
| --- | --- | --- | --- |
| AG3335A / AG3335M family | Airoha (MediaTek group) | 台湾 | 等級B（L1S対応あり（条件付き）） |
| AT6668 | CASIC (Zhongke Micro) | 中国 | 等級B（L1S対応あり（条件付き）） |
| HD-1612-BV1 (chip undisclosed) | LOCOSYS | 台湾 | 等級B（L1S対応あり（条件付き）） |
| OEM7 family (OEM719/729/7500/7600/7700/7720) | NovAtel (Hexagon) | カナダ | 等級B（L1S対応あり（条件付き）） |
| GPS-154 / GSU-151 / GSU-141 | Position (Japan) | 日本 | 等級B（L1S対応あり（条件付き）） |
| CXD5610GF (SPRESENSE GNSS add-on board) | Sony Semiconductor Solutions | 日本 | 等級B（L1S対応あり（条件付き）） |
| UC6580A | Unicorecomm | 中国 | 等級B（L1S対応あり（条件付き）） |
| MAX-M10S | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| MIA-M10Q | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| NEO-F10N | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| NEO-M8N/M8Q/M8M/M8J (SPG 3.01) | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| NEO-M9N | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| SAM-M10Q | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| SAM-M8Q | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| UBX-M10050-KB (M10 chip) | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| NEO-M8T / LEA-M8T (TIM) | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| UBX-M8030-KT/-KT-FT/-Kx-DR (chip) | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| ZED-F9P | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |
| ZED-X20P | u-blox | スイス | 等級B（L1S対応あり（条件付き）） |

</details>

<details>
<summary>等級C：仕様上はL1S対応だが未検証（24件）</summary>

| チップ | メーカー | 国 | L1S判定 |
| --- | --- | --- | --- |
| AG3352 | Airoha (MediaTek group) | 台湾 | 等級C（仕様上はL1S対応だが未検証） |
| UMSZ6 series (eRideOPUS 9 inside) | Alps Alpine / Furuno | 日本 | 等級C（仕様上はL1S対応だが未検証） |
| Cohac QZNEO (receiver) | Core Corporation | 日本 | 等級C（仕様上はL1S対応だが未検証） |
| GN-87 | Furuno | 日本 | 等級C（仕様上はL1S対応だが未検証） |
| GT-88 | Furuno | 日本 | 等級C（仕様上はL1S対応だが未検証） |
| LS2003H-Vx (chip undisclosed) | LOCOSYS | 台湾 | 等級C（仕様上はL1S対応だが未検証） |
| MJ-2010-GL1 / MJ-2001-GL1 | Magellan Systems Japan | 日本 | 等級C（仕様上はL1S対応だが未検証） |
| GM-M02 (AG3335 inside) | Navisys | 台湾 | 等級C（仕様上はL1S対応だが未検証） |
| Teseo-VIC6A (STA8600A inside) | STMicroelectronics | スイス（本社・欧州） | 等級C（仕様上はL1S対応だが未検証） |
| PolaRx5 / PolaRx5e (reference receiver) | Septentrio | ベルギー | 等級C（仕様上はL1S対応だが未検証） |
| CXD5603GF | Sony Semiconductor Solutions | 日本 | 等級C（仕様上はL1S対応だが未検証） |
| BD990 / BD992 / BD9250 (Maxwell 7) | Trimble | アメリカ | 等級C（仕様上はL1S対応だが未検証） |
| UM980 | Unicorecomm | 中国 | 等級C（仕様上はL1S対応だが未検証） |
| MAX-F10S | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| MAX-F11N / MAX-M11N | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| MIA-F10Q | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| NEO-F9P-15B | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| NEO-M8U (UDR) | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| NEO-M9L | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| NEO-M9V-20B (MDR 2.16) | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| SAM-M11N | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| UBX-F10 chip (F10050/F10150) | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| ZED-F9K-00B (LAP 1.20) | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |
| ZED-F9R | u-blox | スイス | 等級C（仕様上はL1S対応だが未検証） |

</details>

<details>
<summary>等級D：L1S対応なし（27件）</summary>

| チップ | メーカー | 国 | L1S判定 |
| --- | --- | --- | --- |
| HD9310 / TAU1302 / TAU1303 | Allystar | 中国 | 等級D（L1S対応なし） |
| TAU1201 / TAU1204 | Allystar | 中国 | 等級D（L1S対応なし） |
| TAU951M-P2 series | Allystar | 中国 | 等級D（L1S対応なし） |
| HD8040 series (Cynosure III) | Allystar / Huada | 中国 | 等級D（L1S対応なし） |
| BCM47755 | Broadcom | アメリカ | 等級D（L1S対応なし） |
| Reach M2 (chip undisclosed) | Emlid | ハンガリー | 等級D（L1S対応なし） |
| GT-100 / GT-90 / GT-9001 | Furuno | 日本 | 等級D（L1S対応なし） |
| GV-87 | Furuno | 日本 | 等級D（L1S対応なし） |
| Phantom 40 (P40) | Hemisphere GNSS | アメリカ | 等級D（L1S対応なし） |
| Dimensity 9300 / 9300+ integrated GNSS | MediaTek | 台湾 | 等級D（L1S対応なし） |
| nRF9160 GNSS | Nordic Semiconductor | ノルウェー | 等級D（L1S対応なし） |
| Snapdragon 855 integrated GNSS | Qualcomm | アメリカ | 等級D（L1S対応なし） |
| L26 | Quectel | 中国 | 等級D（L1S対応なし） |
| L76K (AT6558R / CASIC) | Quectel | 中国 | 等級D（L1S対応なし） |
| LC29H series | Quectel | 中国 | 等級D（L1S対応なし） |
| LC79H series | Quectel | 中国 | 等級D（L1S対応なし） |
| LG290P / LG580P / LG680P | Quectel | 中国 | 等級D（L1S対応なし） |
| LG69T series (ST platform) | Quectel | 中国 | 等級D（L1S対応なし） |
| LG77L(C) | Quectel | 中国 | 等級D（L1S対応なし） |
| SIM65M-C (ICOE engine) | SIMCom | 中国 | 等級D（L1S対応なし） |
| STA8135GA (Teseo V chip) | STMicroelectronics | スイス（本社・欧州） | 等級D（L1S対応なし） |
| Teseo-LIV3F / Teseo-VIC3DA | STMicroelectronics | スイス（本社・欧州） | 等級D（L1S対応なし） |
| Teseo-LIV4F / LIV4FM | STMicroelectronics | スイス（本社・欧州） | 等級D（L1S対応なし） |
| mosaic-H / mosaic-CLAS | Septentrio | ベルギー | 等級D（L1S対応なし） |
| mosaic-X5 | Septentrio | ベルギー | 等級D（L1S対応なし） |
| UM960E | Unicorecomm | 中国 | 等級D（L1S対応なし） |
| UM981 / UM981S | Unicorecomm | 中国 | 等級D（L1S対応なし） |

</details>

<details>
<summary>等級E：判定不能（30件）</summary>

| チップ | メーカー | 国 | L1S判定 |
| --- | --- | --- | --- |
| AST-500 | Accord Software & Systems | インド | 等級E（判定不能） |
| iPhone integrated GNSS (A18 Pro generation, chip undisclosed) | Apple | アメリカ | 等級E（判定不能） |
| BCM47765 / BCM4778 | Broadcom | アメリカ | 等級E（判定不能） |
| AT6558 / AT6558R (ATGM336H modules) | CASIC (Zhongke Micro) | 中国 | 等級E（判定不能） |
| eRideOPUS 9 (ePV9000B) | Furuno | 日本 | 等級E（判定不能） |
| GPS 19x HVS / NMEA 2000 (chip undisclosed) | Garmin | アメリカ | 等級E（判定不能） |
| Crescent P206 / P207 | Hemisphere GNSS | アメリカ | 等級E（判定不能） |
| JG11 | JRC (Japan Radio) | 日本 | 等級E（判定不能） |
| MT3333 | MediaTek | 台湾 | 等級E（判定不能） |
| MT3337 / MT3337E | MediaTek | 台湾 | 等級E（判定不能） |
| MT3339 | MediaTek | 台湾 | 等級E（判定不能） |
| Type 2GQ | Murata | 日本 | 等級E（判定不能） |
| Snapdragon 8 Gen 3 / 8 Elite integrated GNSS | Qualcomm | アメリカ | 等級E（判定不能） |
| QLX3Gx | Qualinx | オランダ | 等級E（判定不能） |
| L86 (MT3333) / LC86L | Quectel | 中国 | 等級E（判定不能） |
| SIM65M / SIM68M | SIMCom | 中国 | 等級E（判定不能） |
| Exynos 2400 integrated GNSS | Samsung | 韓国 | 等級E（判定不能） |
| PX1122R (Phoenix) | SkyTraq | 台湾 | 等級E（判定不能） |
| PX1125R / PX1125T / PX1172RH (Phoenix) | SkyTraq | 台湾 | 等級E（判定不能） |
| S1216 family (Venus 8) | SkyTraq | 台湾 | 等級E（判定不能） |
| CXD5605AGF / CXD5642GF | Sony Semiconductor Solutions | 日本 | 等級E（判定不能） |
| UB4B0 / UB4B0M | Unicorecomm | 中国 | 等級E（判定不能） |
| UC6580 | Unicorecomm | 中国 | 等級E（判定不能） |
| UM982 | Unicorecomm | 中国 | 等級E（判定不能） |
| LEA-F9T-20B (TIM 2.22) | u-blox | スイス | 等級E（判定不能） |
| NEO-6M | u-blox | スイス | 等級E（判定不能） |
| NEO-7M | u-blox | スイス | 等級E（判定不能） |
| NEO-F10T (TIM 3.02) | u-blox | スイス | 等級E（判定不能） |
| NEO-M8P / NEO-M8L / LEA-M8F | u-blox | スイス | 等級E（判定不能） |
| ZED-F20P | u-blox | スイス | 等級E（判定不能） |

</details>

## 注意

- Flashへの書き込みは行いません。RAM UART BridgeはRAM実行のみで、機器をリセットすれば元のファームウェアに戻ります
- コンソール照会は読み取り専用のコマンドのみを送ります。設定変更・送信・再起動を起こすコマンドは送りません
- 生ログには、機器が出力した位置座標等の情報が含まれる場合があります。ログを共有する場合は内容を確認してください
- 判定は機器の応答と収録データに基づくもので、L1S受信の成功を保証するものではありません。対応ファームウェアやGNSS内部ファームウェアの更新が別途必要な場合があります

## 謝辞

RAM UART Bridgeは、t-miuraさんの成果物を使用しています。Cardputer ADVとUnit C6Lを、書き換えなし（RAM実行のみ）でUSB-UARTブリッジ化し、内蔵・接続GNSSへ直接問い合わせる経路は、t-miuraさんのこの成果物なしには実現できませんでした。深く感謝いたします。

- t-miuraさん: https://github.com/t-miura/C6L-GroveUART-Bridge
- Webローダー: https://t-miura.github.io/C6L-GroveUART-Bridge/

あわせて、L1S対応の実証と情報共有でお世話になった方々に感謝いたします。

- qpsk1234さん: T1000-E（AG3335M）のバイナリ出力からL1Sを取り出す方式の実証
- sake846さん: DCX試験用Meshtasticテスト版の公開と、対象機種・GNSS内部ファームウェア更新に関する情報共有
- だて_dateさん: T-Deck Plus（MIA-M10Q搭載ロット）でのQZSS-DCR受信確認などの情報共有
- yakitamaさん: M5Stack GPSユニット等のモジュール情報の共有

## ライセンス・免責

本ツールは現状のまま提供されます。判定結果は機器の応答と収録データに基づくもので、受信の成功を保証するものではありません。本ツールの使用により生じた損害について、作者は責任を負いません。

作者: YNGMT
