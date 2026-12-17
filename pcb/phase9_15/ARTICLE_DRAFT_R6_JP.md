# AI・自動PCB設計の「偽PASS」を構造的に殺す — KiCad 10 + ngspice + CP-SATによるfail-closed設計検証エンジンの記録

> **前提と適用範囲の明示**  
> 本記事で紹介する `KiLoop`（Lab段階のRound 6監査とRound 7拡張に基づく公開版。著作権・ライセンスの内訳は[第三者通知](../../THIRD_PARTY_NOTICES.md)を参照）は、公式 KiCad `10.0.9` ERC/DRC・`ngspice-42`・`XC-DSC v4.00` と連動した **オープンなfail-closed PCB設計・電気検証エンジン** です。電気モデルの検証水準は **`MODEL_LUMPED_PROXY`（集中定数プロキシ）** に限定され、物理3D EM・SI/PI/EMI認証や製造出荷保証の代替ではありません。また、高密度4層未知基板の完全配線閉鎖は未解決課題として正直に開示しています。

## 1. なぜ「自動配線の絵」ではなく「偽PASS根絶」から始めたのか

自動PCB設計やAI支援レイアウトのデモは華やかですが、現役のハードウェア設計者が真っ先に確認するのは「DRCが本当にゼロか」「電気検証が本当に走ったのか」です。

実際、私たちのプロジェクトでも Round 5 完了時点の外部独立監査で、**致命的な「偽PASS」反例**が4つ見つかりました。

1. **`ngspice` が存在しないのに `PASS` になる**: `SPICE-MODEL` が `SKIPPED_NO_SIMULATOR` を返しているにもかかわらず、集約判定が `PASS` に丸められ、`strict_model=True` でも電気ドメインが通ってしまう。
2. **必須電源レール（`VDDCORE`）が評価対象から蒸発する**: コンデンサや配線寄生モデルが欠落していると `run_pdn_model` の評価リストから `VDDCORE` 自体が消え、`PDN PASS / UNKNOWN 0件` を返す。
3. **PDN評価帯域の逆転・範囲外で偽合格する**: 100 nF 単一コンデンサ（$Z_{\text{target}} = 0.1\,\Omega$）は正常帯域で $1.58785\,\Omega$ に達して `FAIL` するのに、周波数帯域を逆転させたり解析範囲外を指定したりすると `target_exceeded=False` になる。
4. **未接続の同一ネットTHTパッドがGNDスロット違反を隠蔽する**: 同一の 0.75 mm GNDスロットに対して、対象配線に接続していない近傍の同一ネットTHTパッドを置くと、アンチパッド除外処理が誤作動して `RP-SLOT-001` が見逃され `PASS` になる。

Round 6 の主目的は、新機能を増やすことではなく、**これらの偽PASSを構造的に不可能にしたうえで、実在MCU基板と未知のOSS基板で正直な一次証跡を取り直すこと**でした。

![P0偽PASS根絶マトリクス](assets/fig3_p0_false_pass_matrix.svg)

## 2. P0修正：実行状態・検証状態・適用性の厳格分離（G1–G3）

### 状態モデルの分離（G1）
`p13_electrical_engine.py` と `cli.py` で、各サブモデルの **実行状態（`execution_status`）**・**検証状態（`verification_status`）**・**適用性（`applicability`）**・**集約状態（`status`）** を明確に分離しました。

`strict_model=True` において、`SKIPPED_NO_SIMULATOR`・`SIMULATED_UNVERIFIED`・`DECK_EMITTED_ONLY`・必須電源での `NO_PDN_RAILS`・タイムアウト・数値照合失敗・未知ステータスは、いかなる経路でも `PASS` に変換されず `BLOCKED` または `GATE_FAIL` になります。

### PDN必須レールの権限統合と帯域バリデーション（G2）
必須電源レールの確定をネット名推測だけに頼らず、回路図の電源端子・デバイス固有電源ドメイン・IC負荷・明示 `rail_specs`・コンデンサ・配線寄生・電源プレーンを統合して導出するように改めました。さらに `pdn_config.json` に対して不明キー・欠落キー・`NaN/Inf/<=0`・帯域大小関係・解析範囲整合・デバイス／ハッシュ拘束を厳格検証し、空帯域は即座に `BLOCKED` としています。

### Return Path と Loop Inductance の物理根拠化（G3）
`RP-MODEL` のTHTアンチパッド除外は、**実際に信号終端として接続しているTHTパッド**に限定し、未接続の同一ネットTHT・異ネットTHT・NPTHによるマスクを禁止しました。`LOOP-L-MODEL` でもデバイスモデル由来の物理 `VIN`/`GND`/`SW` ピン特定を必須とし、`routed_path_complete=False` の欠落経路をゼロ寄生として `PASS` しないよう `UNKNOWN` 扱いとしました。

これらP0回帰群は **外部非公開依存ゼロのTier-1スタンドアロン試験（20/20 OK、GitHub Actions CI 付属）** およびフル試験（P13+CLI 31/31 OK）、独立読み取り専用監査（G6-Mid）を経て確定しています。

## 3. 実在MCUキャリア（`dsPIC33AK512MPS506` QFN64）での対照実験と4層P13警告ゼロ化（G4 + R7）

P0ゲートを厳格化したうえで、Microchip `dsPIC33AK512MPS506` QFN64 M7 の実キャリア基板を対象に、`DS70005591D` §2.4–2.7 に準拠した3 MHz Buck周辺回路（Würth `74479777310A` 10 µH、Murata `GRM21BR71C106KE15L` 10 µF、Samsung `CL10B104KB8NNNC` 100 nF 等、実在MPN 19部品 BOM、QFN64 EPペースト開口制御＋サーマルビア4本、3点フィデューシャル）を実装し、`XC-DSC v4.00` でのコンパイル・リンクも通しました。

![Arm A対Arm EレイアウトおよびPDNインピーダンス比較](assets/fig1_g4_arm_a_vs_arm_e_pdn.svg)

2層 Arm E では `enable_clock_return_path_guard` により公式 KiCad `10.0.9` DRCエラー0件かつ `INTEGRATED_PASS` を達成しましたが、2層基板固有の制約（`h = 1.51 mm` および `B.Cu` 配線による GND 分断）により、P13 電気モデルに **49 件の `WARN`**（`RP-SLOT-001` 41件、`RP-STITCH-001` 7件、`LOOP-HOT-001` 1件 `16.59 nH`）が残っていました。

そこで **Round 7** では、同一回路図（`ERC = 0` エラー）・同一 PDN/熱ルール仕様のまま、標準 4層スタックアップ **SIG-GND-GND-SIG（JLC04161H-7628 1.6 mm: `F.Cu` 0.035 / PP `0.20 mm` / `In1.Cu` ベタ GND / Core `1.065 mm` / `In2.Cu` ベタ GND / PP `0.20 mm` / `B.Cu` 0.035）** へ移行し、P13 電気モデルの全 5 サブモデル **`PASS`・P13 警告 0 件**（`49 -> 0`、なお静的アダプタ `p9_status` は `WARN` 残存）を達成しました。なお Round 7 では 6 本の GND ステッチビアおよび内層トラック Keepout は入力テンプレート（`scripts/build_carrier_4l.py`）側で決定論的に注入しており、ルータ自身の自動リターンビア挿入は次段階（R8）の課題です。また PDN 目標インピーダンスは小電流キャリア前提の設計予算（`VDDCORE`: `1.1 V × 5% / 0.10 A = 0.55 Ω`、実測帯域最大 `0.247 Ω @ 100 MHz`；`+3V3`: `3.3 V × 5% / 0.15 A = 1.10 Ω`、実測帯域最大 `0.157 Ω @ 100 kHz`）に基づきます。

![4層実配線銅箔レイアウト図](assets/fig6_r7_carrier_4l_layout.svg)

![2層Arm E対4層P13警告ゼロキャリア比較](assets/fig5_r7_carrier_2l_vs_4l.svg)

公式 KiCad `10.0.9` ERC/DRC および `ngspice-42` での実測比較は以下の通りです（`strict_model=True`, `strict_constraints=True`, `seed=42`）。

| 評価項目 | 2層 Arm A (R6) | 2層 Arm E (R6) | **4層 SIG-GND-GND-SIG (R7)** | 負対照（`pdn_config` なし） |
| :--- | :---: | :---: | :---: | :---: |
| 公式 KiCad `10.0.9` ERCエラー | 0 | 0 | **0** | — |
| 終了コード / 実行時間 | `rc=1` / 106.33s | `rc=0` / 79.48s | **`rc=0` / 36.36s** | `rc=2` |
| `routing_legality`（公式DRC） | PASS | PASS（新規0・未接続0） | **PASS（新規0・未接続0）** | PASS |
| `constraint_authority` / `p9_status` | PASS / WARN | PASS / WARN | **PASS / WARN** | PASS / — |
| `pdn_model`（実測最大 $Z$） / `spice_model` | PASS / `VERIFIED_PASS` | PASS / `VERIFIED_PASS` | **PASS (`0.247 Ω` / `0.157 Ω`) / `VERIFIED_PASS`** | `UNKNOWN` |
| `rp_model` (`RP-SLOT` / `RP-STITCH`) | FAIL | WARN（41 + 7件） | **PASS（0 + 0件）** | — |
| `loop_l_model`（`U1` Buck、WARN閾値 `15.0 nH`） | FAIL | WARN（`16.59 nH`） | **PASS（`5.87 nH`, `-64.6%`）** | — |
| P13 電気モデル警告総数 (`MODEL_LUMPED_PROXY`) | FAIL | 49件 | **0件（err:0 / warn:0 / info:0）** | `UNKNOWN` |
| `integration_status` | `GATE_FAIL` | `INTEGRATED_PASS` | **`INTEGRATED_PASS` (`reasons=[]`)** | **`BLOCKED`** |
| Relocated verify / 製造出力 | — | `rc=0` / — | **`rc=0` / Gerber+Drill 13ファイル** | — |

## 4. 外部定番ルータ対照ベンチ：FreeRouting CLI `v2.6.0` vs `r6_improved`（全11基板）

Round 6 の未知OSS 6基板（G6-Unseen）および SparkFun-5 の計 **11 枚の公開ライセンス基板** について、定番OSS自動配線ツール **FreeRouting CLI `v2.6.0`** との同一条件対照ベンチを実施しました（同一未配線 `.kicad_pcb` 入力、同一 wall-clock 予算：G6 2層 `90s`・G6 4層/SF5 `60s`、同一の公式 KiCad `10.0.9` DRC＋zone refill 評価）。FreeRouting 側は `-mp 100` だと予算内に `.ses` を出力せずタイムアウトする基板が出たため、予算内に `.ses` を出力できる **`-mp 5`** を採用しています。

フェアネスのため、合算未接続数 `376` 件の内訳には重要な注意点があります。**353 件（93.9%）は 60 秒予算到達時に `.ses` 未出力でタイムアウト（`TIMEOUT_NO_SES`）した 4 基板（`u4`, `u6`, `dpad`, `nav`）の初期ラッツネスト数**であり、また `-mp 5` は高速基板（`lis3dh`, `u3`, `bmv080`）を 9〜15 秒で早期終了させます。そこで **FreeRouting が実際に `.ses` を出力した 7 基板だけ** で比較すると、未接続数は **FreeRouting `23` 件 vs `r6_improved` `27` 件** と互角である一方、KiCad `10.0.9` zone refill 後の **新規 DRC エラーは FreeRouting `53` 件 vs `r6_improved` `0` 件** と明確な差がつきます。

![FreeRouting v2.6.0対KiLoop対照ベンチ](assets/fig4_r7_freerouting_vs_r6.svg)

| 基板（層数・ライセンス） | 予算 | FreeRouting `v2.6.0` (`-mp 5`)<br>new_err / unconn / 判定 / 時間 | `r6_improved` (seed 42; 3-seed)<br>new_err / unconn / 判定 / 時間 |
| :--- | :---: | :---: | :---: |
| `r6_u1_fader_buddy` (2L, Apache-2.0) | 90s | `1` (`starved_thermal`) / `3` / FAIL / 57.6s | `0` / `7` (7,7,7) / FAIL / 79.8s |
| `r6_u2_wio_sx1262` (2L, CC-BY-SA 4.0) | 90s | `3` (`copper_edge_clearance`) / `7` / FAIL / 61.4s | `0` / `17` (17,17,17) / FAIL / 80.4s |
| `r6_u3_sf_stc31` (2L, CC-BY-SA 4.0) | 90s | `44` (`edge:18, mask:16, clr:6, therm:4`) / `7` / FAIL / 14.1s | **`0` / `0` / PASS (3/3)** / 25.0s |
| `r6_u4_can_bus_analyzer` (4L, CERN-OHL-P v2) | 60s | `TIMEOUT (NO_SES)` / `99` / FAIL / 60.0s | `0` / `14` (5,14,14) / FAIL / 54.1s |
| `r6_u5_mcu_datalogger` (4L, MIT) | 60s | **`0` / `0` / PASS** / 19.0s | `0` / `3` (4,3,2) / FAIL / 53.7s |
| `r6_u6_stepper_controller` (4L, MIT) | 60s | `TIMEOUT (NO_SES)` / `138` / FAIL / 60.1s | `0` / `20` (20,20,22) / FAIL / 54.3s |
| `sparkfun_bmv080` (2L, CC-BY-SA 4.0) | 60s | `4` (`therm:3, mask:1`) / `4` / FAIL / 15.2s | **`0` / `0` / PASS (3/3)** / 32.0s |
| `sparkfun_lis3dh_micro` (2L, CC-BY-SA 4.0) | 60s | `0` / `2` / FAIL / 9.0s | **`0` / `0` / PASS (3/3)** / 7.8s |
| `sparkfun_qwiic_dpad` (2L, CC-BY-SA 4.0) | 60s | `TIMEOUT (NO_SES)` / `58` / FAIL / 60.0s | **`0` / `0` / PASS (3/3)** / 29.5s |
| `sparkfun_qwiic_imu_bmi330` (2L, CC-BY-SA 4.0) | 60s | `1` (`starved_thermal`) / `0` / FAIL / 20.5s | **`0` / `0` / PASS (3/3)** / 14.1s |
| `sparkfun_qwiic_nav` (2L, CC-BY-SA 4.0) | 60s | `TIMEOUT (NO_SES)` / `58` / FAIL / 60.0s | **`0` / `0` / PASS (3/3)** / 53.7s |
| **`.ses` 出力済み小計 (7 基板)** | 60s/90s | **新規DRC 53件 / 未接続 23件 / 1/7 PASS** | **新規DRC 0件 / 未接続 27件 / 4/7 PASS** |
| **G6-Unseen 小計 (6 基板)** | 90s/60s | **新規48 / 未接続254 / 1/6 PASS** | **新規0 / 未接続61 (平均58.7) / 1/6 PASS** |
| **SparkFun-5 小計 (5 基板)** | 60s | **新規5 / 未接続122 / 0/5 PASS** | **新規0 / 未接続0 / 5/5 PASS (15/15 seeds)** |
| **全 11 基板合算** | 60s/90s | **新規DRC 53件 / 未接続 376件 / 1/11 PASS** | **新規DRC 0件 / 未接続 61件 / 6/11 PASS** |

この対照ベンチから見えてきた構造的なトレードオフは明確です。中密度4層基板 `r6_u5_mcu_datalogger` では FreeRouting が 19.0s で完走 PASS（`r6_improved` は新規DRC 0・未接続 2〜4本）する一方、Specctra DSN/SES は open-loop であるため KiCad zone refill 後の `copper_edge_clearance`・`solder_mask_bridge`・`starved_thermal` を合計 **53 件** 発生させます。閉ループで公式 KiCad `10.0.9` DRC を検証する `r6_improved` は、**全 11 基板で新規 DRC エラー 0 件**を維持しています。

![G5 Focus 3・SparkFun-5およびG6未知6基板ベンチマーク](assets/fig2_g5_g6_unseen_benchmark.svg)

## 5. 正直な限界と今後の課題

1. **高密度4層未知基板の完全閉鎖率（G6-Unseen `3/18`）**: 新規DRCエラーは全18回ゼロ、未接続も R5 比 70.7% 削減しましたが、細ピッチの pad-escape と混雑駆動 Rip-up & Reroute の強化が今後の主課題です。
2. **ルータ主導の自動リターンビア挿入**: R7 では入力テンプレート側で固定注入した 4 層 GND ステッチビアを、`p10_router.py` の配線探索へ自動統合する予定です。
3. **4層実基板の発注と物理波形相関**: Round 7 で Gerber/Drill 13ファイルを出力した4層 `dsPIC33AK512MPS506` キャリアを実際に製造し、`ngspice-42` のPDN予測と VNA / オシロスコープ実測を突き合わせる予定です。

## 6. 1コマンド再現手順と一次証跡

公開版 [KiLoop](https://github.com/nekonoe41/KiLoop) のルートで、非公開依存ゼロの **Tier-1 fail-closed検証スイート（20テスト）** と **4層キャリア入力生成**を実行できます。必要な依存と[現在のCI](../../.github/workflows/kiloop-ci.yml)は[README](../../README.md)を参照してください。歴史的な監査結果は現版の回帰結果と区別します。

```bash
bash scripts/bootstrap_r6_repro.sh --clone-upstream --tier1
python3 scripts/build_carrier_4l.py
```

- Round 6 一次証跡サマリ: `pcb/phase9_15/RESULTS_R6.md` / `pcb/phase9_15/r6_evidence/`
- Round 7 対照ベンチ・4層キャリア一次証跡: `pcb/phase9_15/r7_evidence/`
- 自前設計4層キャリア入力フィクスチャ: `pcb/fixtures/dspic33ak_carrier_arm_e/`
- 独立読み取り専用監査記録: `pcb/phase9_15/REVIEW_R6.md`
- 機械可読判定JSON: `pcb/phase9_15/structured_verdicts_r6.json`
