# ロボット側位置制御（CM4 で位置ループを閉じる構成）

## 目的

従来は crane（AI）側で位置制御ループを閉じ、その出力である速度指令を無線で
ロボットへ送っていた。この構成では **不安定で遅延が乗る無線経路が位置制御
ループの内側に入る**。

新構成では crane は `VisibilityGraphPlanner` が生成した **位置指令** を送り、
ロボット側の CM4 が位置制御ループを閉じて **速度指令** をマイコン（G474）へ
渡す。無線経路はループの外側（目標値の更新経路）に移動する。

このドキュメントは、その構成を **シミュレータ上で実機とできるだけ同じ形** で
再現するための、3 リポジトリ間の統合仕様を定める。

## 構成の対応

### 実機

```text
crane ──UDP broadcast :12345 (mode 4 位置指令)──> CM4: ai_cmd_v2.out
                                                     │ 位置制御ループ
                                                     ↓ UART /dev/serial0 72B (mode 3 速度指令)
                                                  G474 (500 Hz): 加速度制御・タイヤ速度制御
                                                     │ UART 128B feedback
                                                     ↓
                                                  CM4: forward_robot_feedback.out
                                                     ↓ multicast 224.5.20.(100+N):50100+N
                                                  crane / host ツール
```

### シミュレータ

```text
crane ──UDP :12345 (mode 4 位置指令)──> cm4_sim
                                          │ 位置制御ループ（実機と同一コード）
                                          ↓ UDP :12346 (mode 3 速度指令)
                                     simulator-cli  ← G474 + ロボット物理 を担当
                                          │ ibis feedback 128B
                                          ↓ UDP :50100+id
                                       cm4_sim
                                          ↓ multicast 224.5.20.(100+id):50100+id
                                       crane / host ツール
```

**対応関係**

| 実機 | シミュレータ | 備考 |
|---|---|---|
| crane | crane | 変更なし（送信先ポートのみ切替） |
| 無線 (WiFi) | UDP + 劣化注入 | `cm4_sim` の入力側で遅延・ジッタ・ロスを注入 |
| CM4 位置制御 | `cm4_sim` | **実機と同一の position_controller ライブラリを使う** |
| UART CM4→G474 | UDP :12346 | |
| G474 の速度・加速度制御 | `simulator-cli` の `IbisCommandAdaptor` | theta P 制御 + 加速度制限 |
| ロボット物理・タイヤ | `simulator-cli` (amun/Bullet) | |
| UART G474→CM4 feedback | ibis feedback 128B (UDP) | |

シミュレータは **G474 とロボット本体** を担当する。位置制御は行わない。

## パケット契約

### SSOT

`RobotCommandSerializedV2`（64 バイト）の正本は
`crane/crane_sender/include/crane_sender/robot_packet.h` とする。

現在のオフセット一致状況（2026-09-13 実測）:

| リポジトリ | ファイル | 状態 |
|---|---|---|
| crane | `crane_sender/include/crane_sender/robot_packet.h` | 正本 |
| G474_Orion_main | `Core/Inc/robot_packet.h` | byte 0..31 一致（32..37 は未使用のため未定義。問題なし） |
| framework | `src/simulator/ibis_protocol.h` | 一致 |
| **Orion_CM4** | `cm4/bridge/robot_packet.h` | **不一致（旧レイアウト）** |

Orion_CM4 のコピーは `ACCELERATION_LIMIT` が無いため **byte 12 以降が 2 バイト
ずれている**（`FLAGS`=20、`CONTROL_MODE`=21）。現在これが顕在化していないのは、
`forward_ai_cmd_v2.cpp` が受信バイト列を `memcpy` でそのまま UART へ転送する
**単なるバイト転送器** であり、デシリアライズ結果をデバッグ表示にしか使って
いないため。CM4 がパケットを解釈して制御ループを閉じた瞬間、これは正真正銘の
バグになる。**新構成の実装前に必ず統一すること。**

### バイトオフセット（正本）

```text
 0      HEADER
 1      CHECK_COUNTER
 2..3   VISION_GLOBAL_X            (float, range 32.767)
 4..5   VISION_GLOBAL_Y            (float, range 32.767)
 6..7   VISION_GLOBAL_THETA        (float, range PI)
 8..9   TARGET_GLOBAL_THETA        (float, range PI)
10      KICK_POWER                 (value * 20)
11      DRIBBLE_POWER              (value * 20)
12..13  ACCELERATION_LIMIT         (float, range 32.767)
14..15  LINEAR_VELOCITY_LIMIT      (float, range 32.767)
16..17  ANGULAR_VELOCITY_LIMIT     (float, range 32.767)
18..19  LATENCY_TIME_MS            (uint16)
20..21  ELAPSED_TIME_MS_SINCE_LAST_VISION (uint16)
22      FLAGS
23      CONTROL_MODE
24..31  CONTROL_MODE_ARGS          (mode により意味が変わる union)
32..33  TARGET_GLOBAL_POS_X        (float, range 32.767)
34..35  TARGET_GLOBAL_POS_Y        (float, range 32.767)
36..37  TERMINAL_VELOCITY          (float, range 32.767)
```

FLAGS: bit0 `IS_VISION_AVAILABLE` / bit1 `ENABLE_CHIP` / bit3 `STOP_EMERGENCY`

### 制御モード

| 値 | 名前 | ARGS (24..31) | 送信元 → 受信先 |
|---|---|---|---|
| 3 | `POLAR_VELOCITY_TARGET_MODE` | `target_global_velocity_r`, `target_global_velocity_theta` | CM4 → G474 / cm4_sim → simulator-cli |
| 4 | `POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE` | `terminal_velocity_x`, `terminal_velocity_y` | crane → CM4 / crane → cm4_sim |

#### mode 4 の終端速度フィールドの意味（重要）

mode 4 は終端速度を 2 か所で運ぶが、**これらは冗長ではなく意味が違う**。

| フィールド | 位置 | 意味 |
|---|---|---|
| `terminal_velocity_x` / `terminal_velocity_y` | ARGS 24..27 | 目標位置に到達した瞬間の速度**ベクトル**（グローバル座標, m/s）。フィードフォワード項であり、向きに意味がある |
| `terminal_velocity`（= crane の `speed_limit_at_target`） | 32..37 の 36..37 | 上のベクトルの**大きさに対する上限**（スカラ）。名前に反して「終端速度そのもの」ではない |

**受信側（CM4）が適用すべき規則**（`crane_sender/src/sim_position_controller.cpp`
`calculateSimGlobalVelocity()` が参照実装）:

```
feedforward = (terminal_velocity_x, terminal_velocity_y)
if terminal_velocity > 0:        # スカラ上限。0 は「上限なし」であって「停止」ではない
    feedforward = clampNorm(feedforward, terminal_velocity)
```

- **送信側に整合義務は無い。** クランプするのは受信側。
  `|v_xy| == terminal_velocity` を crane に要求しない。
- `terminal_velocity == 0` は **上限なし**（クランプをスキップ）。
  停止させたい場合は `terminal_velocity_x/y` 自体を 0 にする。実際
  `visibility_graph_planner.cpp` の到達時分岐はそうしている。
- なお現行の VisibilityGraphPlanner は非最終ウェイポイントで
  `speed_limit_at_target = terminal_speed` かつ
  `terminal_velocity_xy = direction * terminal_speed` を入れるので、結果として
  両者の大きさは一致する。これは実装の都合であって仕様上の保証ではない。

#### 伝送されないフィールド

`crane_msgs/msg/PositionTargetMode.msg` の `position_tolerance` は
**ibis パケットに載っていない**（`createRobotPacket()` が送っていない）。
参照実装は到達判定に
`error.norm() <= position_tolerance && feedforward.norm() < 1e-4` を使うため、
CM4 はこの判定をそのまま再現できない。

暫定方針: CM4 側の固定定数（例 0.02 m）を使う。
ARGS には 28..31 の 4 バイトが空いているので、精度が問題になるなら
`position_tolerance` を 28..29 へ載せる拡張が可能。その場合は 4 リポジトリすべての
`robot_packet.h` を同時に更新すること。

**`CONTROL_MODE_ARGS` は union であり、`CONTROL_MODE` を見ずに復号してはならない。**
mode 4 のパケットを mode 3 として復号すると、`terminal_velocity_x/y` が
`r/theta` として読まれ、無言で暴走する。

### パケット全体

1 スロット = `robot_id` 1 バイト + コマンド 64 バイト = 65 バイト。
11 スロット固定で 715 バイト。送信元が制御しないロボットのスロットは
ゼロ埋めする（受信側は `ibisSlotIsEmpty()` 相当で明示的にスキップすること）。

## ポート割当

| 経路 | アドレス:ポート | 備考 |
|---|---|---|
| crane → cm4_sim（位置指令） | `127.0.0.1:12345` | 実機の AI 指令ポートと同じ |
| cm4_sim → simulator-cli（速度指令） | `127.0.0.1:12346` | `simulator-cli --ibis-port 12346` |
| simulator-cli → cm4_sim（feedback） | `127.0.0.1:50100+id` | `--ibis-feedback-addr 127.0.0.1`（既定） |
| cm4_sim → crane / host（feedback 再配信） | `224.5.20.(100+id):50100+id` | 実機と同じ multicast。**crane 側に `feedback_sim_mode:=false` が必須**（下記） |
| simulator-cli → crane（vision） | `224.5.23.2:10020`（既定・変更不可） | 変更なし |

### feedback ポートの取り合い（必読・踏むと沈黙して壊れる）

feedback のベースポートは実機と同じ 50100 を使うが、**crane を素の `sim:=true` で
起動すると cm4_sim と衝突する。**

`crane_robot_receiver` は `sim_mode` が真だと購読先を `127.0.0.1` に切り替える
（`robot_receiver_node.cpp:351-352`）。`crane_comm/unicast.hpp:81` は
`addr.is_multicast()` で分岐するため、`127.0.0.1` は multicast 側ではなく
`:138-139` の素の bind に落ち、**グループ参加もしない**。さらに `:78-79` で
`SO_REUSEADDR` と **`SO_REUSEPORT` の両方**を設定している。

つまり `sim:=true` の crane は、cm4_sim が simulator-cli の feedback を受けるために
必要な `127.0.0.1:50100+id` を、まったく同じ形で先に押さえる。

`SO_REUSEPORT` 付きの 2 ソケットが同一ポートを bind した場合の実測（unicast 200 発、
送信元は単一ソケット）:

| | 受信数 |
|---|---|
| socket A | **0** |
| socket B | **200** |

**均等分割ではなく片方が全部取る。** `SO_REUSEPORT` の振り分けは送信元を含む
4-tuple ハッシュで決まるため、simulator-cli が単一ソケットから送る feedback は
単一フローとなり、必ずどちらか一方に全量が入る。どちらが当たるかはハッシュ次第で
実行ごとに変わりうる。

新構成では feedback が位置制御ループ内で**唯一の位置信号**なので、これは
「cm4_sim の位置制御が完全に死ぬ」か「正常に動く」かの二択になり、しかも
実行ごとに変わるため切り分けが極めて困難になる。

**対処**: CM4-in-the-loop 構成では crane に **`feedback_sim_mode:=false`** を渡す
（`crane.launch.xml` に新設済み。既定は `$(var sim)` なので既存構成は不変）。
これで crane は実機と同じ `224.5.20.(100+id):50100+id` の multicast を bind し、
unicast は cm4_sim が独占する。

この条件下では両者は競合しない。multicast 受け（`0.0.0.0:port` bind + group join）と
unicast 受け（`127.0.0.1:port` bind）の同居を実測した結果:

| 送信 | multicast socket | unicast socket |
|---|---|---|
| unicast 200 発 | 0 | 200 |
| multicast 200 発 | 200 | 0 |

完全に分離され、取り違えも取り合いも起きない。

simulator-cli の `--ibis-feedback-addr` の既定値は `127.0.0.1`。
新版の simulator-cli と cm4_sim を組み合わせる場合、共通形式が両側の既定値である。
新版の simulator-cli を旧版の cm4_sim に接続する場合は、送信側に
`--ibis-feedback-format legacy` を指定する。旧版の simulator-cli を新版の
cm4_sim に接続する場合は、受信側に `--simulator-feedback-format legacy` を指定する。
旧版の cm4_sim が旧形式をそのまま再配信する場合、共通形式を要求する Crane との
互換性は保証されない。

vision の出力先ポート・アドレスを変えるオプションは無い（`ibis` ブランチ時点）。
`simulator-cli` は vision を **10020 番**でマルチキャストする（通常の 10006 ではなく、
大会ネットワークでの衝突回避のため）。同一ホストで複数インスタンスを走らせると
vision が混線するので、並列実行が必要ならコンテナのネットワーク分離を使うこと。

また、`simulator-cli` は SSL tracker（`TrackedFrame`）を出力しない。
crane はロボットを tracker 経路で追跡するため、**外部の auto-referee が必要**である
（`docker/scenario/docker-compose.yaml` の `autoref-tigers` がこれを担っている）。

### 指令の位置照合（必読・踏むと沈黙して壊れる）

`simulator-cli` は指令に載っている `vision_global_pos`（byte 2..5）を
フィールド上のロボット位置と突き合わせて、**どちらのチームの何番か**を判定する
（`IbisCommandAdaptor`）。実機の無線には「青/黄」の区別が無く、ロボット自身が
自分宛のスロットだけを読むため、シミュレータ側はこの照合でチームを決めるしかない。

照合の閾値は `IBIS_POSITION_MATCH_THRESHOLD = 0.5` m（`ibis_protocol.h`）である。
**送信側が思っているロボット位置が真の位置から 0.5 m 以上ずれると、その指令は
破棄される。**

実測（`-g 2020B --realism None`、mode 3 で 3 秒指令）:

| 指令の位置ずれ | 3 秒の移動量 |
|---|---|
| 0.00 m | 1.47 m |
| 0.40 m | 1.61 m |
| 0.49 m | 1.07 m |
| **0.60 m** | **0.00 m** |
| 3.00 m | 0.00 m |

この破棄は **2026-09-13 以前は完全に無音**だった。パケットは届き続け、
`check_counter` も進み、警告も出ず、ロボットだけが動かない。「その場で静止せよ」
と指令されている状態と区別が付かない。現在は 1 秒/台 のレート制限付きで

```
ibis: robot 0 command dropped -- vision_global_pos (-3.700, -2.800) is 0.599 m
from the robot, over the 0.50 m match threshold.
```

を出す。最も近い候補までの距離を併記するので、「推定が少し古いだけ」（閾値を
わずかに超える）のか「まったく別の場所を指している」のかを切り分けられる。

**A/B 比較にとっては非対称な罠である。** `cm4_sim` は `--vision-echo-feedback`
で feedback 由来の実位置を `vision_global_pos` に上書きしてから下流へ流すため、
**新構成側はこの破棄に免疫がある**。一方、基準側（crane → simulator-cli 直送）は
crane の world model 推定をそのまま送るので無防備である。crane の推定が 0.5 m
ずれると、**基準側だけが指令を失って動かず、新構成側は正常に動く** — A/B の差が
制御方式の優劣ではなく破棄の有無で決まってしまう。基準側の計測前に、この警告が
出ていないことを必ず確認すること。

### ログのバッファリング（Docker / systemd で踏む）

`simulator-cli` は `main()` で `setvbuf(stdout, nullptr, _IOLBF, 0)` を呼び、
**自分で stdout を行バッファリングする**。呼び出し側が `stdbuf -oL` を付ける必要は無い。

**`stderr` には設定しない。** glibc は stderr を既定で **バッファ無し**にしており、
`_IOLBF` はそれより弱い設定になる（改行で終わらない出力を抱え込むようになる）。
実測（改行なしで出力してから `SIGTERM`）:

| stderr の設定 | 残ったバイト数 |
|---|---|
| 既定（glibc, バッファ無し） | 27 |
| `setvbuf(_IOLBF)` | **0** |

これが無いと、stdout がパイプやファイルのとき（Docker・systemd・テストハーネスは
すべてそう）ブロックバッファリングされ、`log()` は flush しないので **SIGTERM で
書きかけが丸ごと消える**。実測（同一条件、setvbuf の有無だけが違う）:

| | SIGTERM 後のログ |
|---|---|
| setvbuf 無し | **0 バイト / 0 行** |
| setvbuf あり | 1049 バイト / 6 行（破棄警告 3 行を含む） |

**異常時こそログが消える**ため、公開イメージの動作確認で「破棄警告 0 行」という
誤った結論を一度出している（実際には破棄されていた）。

`cm4_sim` / `ai_cmd_v2` も同じ理由で `setvbuf` するようになった（Orion_CM4 `d61a94d`）。

## タイミング契約

### 各段のレート

シミュレータは実時間で動く（wall clock 駆動）。

| 段 | 実機 | シミュレータ |
|---|---|---|
| crane 指令 | 約 60 Hz | vision フレーム毎 = 62.5 Hz |
| CM4 位置制御ループ | 1 kHz（`usleep(1000)` ポーリング） | `--rate-hz`（既定 1 kHz） |
| G474 メインループ | 500 Hz (`MAIN_LOOP_CYCLE`) | 125 Hz（sim 基本ループ 8 ms） |
| vision 送出 | 約 60 Hz | 62.5 Hz（基本ループ 2 回に 1 回） |
| feedback | 約 125 Hz | 125 Hz（基本ループ毎） |

simulator-cli の基本ループは **8 ms = 125 Hz**（`Simulator::setScaling()` の
"scale default timing of 8 milliseconds (125Hz)"）で、vision はその 2 回に 1 回なので
62.5 Hz。Bullet の物理サブステップは 250 Hz（`SUB_TIMESTEP = 1/250.f`）。

CM4 制御ループ 1 kHz に対し G474 相当（シミュレータ基本ループ）が 125 Hz なので、
**実機（1 kHz : 500 Hz）より内側ループが粗い**。制御ゲインを詰める際はこの差を
意識すること。

### feedback はループ駆動である

`simulator-cli` の ibis feedback は独立したタイマーではなく
`Simulator::handleSimulatorTick()` の中（`src/amun/simulator/simulator.cpp`）で
**シミュレータ基本ループ 1 回につき 1 回** 送出される。位置は
`world::SimulatorState`（ground truth）由来なので毎回新鮮である
（`--ibis-feedback-hz` オプションは存在しない）。

新構成では **この feedback の位置が位置制御ループ内で唯一の位置信号** になる。
従来は装飾的なテレメトリだったが、これからは制御品質を直接左右する。

### check_counter の扱い（重要）

G474 の `checkConnect2AI()`（`Core/Src/ai_comm.c`）は
**`check_counter` が変化し続けること** を AI 接続生存の判定に使う。
変化が `AI_CMD_TIMEOUT(0.5) * MAIN_LOOP_CYCLE(500)` = **250 ms** 途切れると
`connected_ai = false` になる。

従来の CM4 は crane のパケットをそのまま転送していたため、`check_counter` は
crane が採番したものだった。新構成では CM4 が自分の制御周期で新しい指令を
生成するので、**CM4 が `check_counter` を自分で採番する** 必要がある。

その結果、G474 の `connected_ai` は **crane の生存を意味しなくなる**。
crane からのパケットが途絶えた場合の安全停止は、CM4 側で明示的に実装すること
（例: crane 無通信が一定時間続いたら `STOP_EMERGENCY` を立てる、または
速度指令をゼロにする）。これは実機・シミュレータ双方に共通の要件である。

### cm4_sim のペーシング

`cm4_sim` は実機の `forward_ai_cmd_v2.cpp` と同じ構造にする。

- `--rate-hz`（既定 1 kHz）の固定周期で回し、最後に受信した feedback を使う。
- **feedback 待ちでブロックしてはならない。** ソケットはノンブロッキングにし、
  届いていなければ前回値で制御する（実機の `usleep(1000)` ポーリングループと同じ）。
- 11 台分を **1 プロセス・1 データグラムに集約** して送る。台数分のプロセスを
  立てると、同一ポートへの送信が増えるだけで実機の構成に近づかない。
- crane の指令は約 60 Hz でしか来ないので、CM4 制御ループはその間
  同じ目標値に対して feedback だけを更新しながら回ることになる。これは実機と同じ。

## framework 側の実装状況（本リポジトリ・実装済み）

- `src/simulator/ibis_protocol.h`
  - `IBIS_MODE_POLAR_VELOCITY_TARGET` (3) / `IBIS_MODE_POSITION_TARGET` (4) を定義。
  - `ibisDeserialize()` が `CONTROL_MODE` を見て ARGS を復号するようになった。
    従来は mode を無視して常に polar velocity として読んでいた。
  - `target_global_pos` / `terminal_velocity` / `vision_global_theta` /
    `is_vision_available` を復号対象に追加。
  - `ibisSlotIsEmpty()` を追加。
- `src/simulator/simulator.cpp` `IbisCommandAdaptor`
  - 空スロットを明示的にスキップ。
  - **mode 3 以外を受け取ったらロボットを停止し、1 秒/台 のレート制限付きで警告**
    を出す。mode 4 が届くのは「cm4_sim が経路に入っていない」設定ミスであり、
    無言で誤解釈するより停止して理由を出すほうが安全かつデバッグしやすい。
  - **`vision_global_pos` の照合に失敗して指令を破棄したときも警告を出す**
    （1 秒/台）。最も近い候補までの距離を併記する。
    「指令の位置照合」節を参照。

simulator-cli 側に位置制御は **実装しない**。実装すると制御則のコピーが
4 つ目になり、`robot_packet.h` が 3 リポジトリで食い違った問題を繰り返す。

## 検証（A/B 比較）

この設計の主張は「無線経路をループ外に出すと、遅延・ジッタ・ロスに強くなる」
である。それを示すには、同じ劣化条件下で旧構成と新構成を比較する必要がある。

比較を成立させるには、**劣化注入点が両構成で同一**でなければならない。
旧構成を「crane → simulator-cli 直送」にすると経路上に注入器が無く、比較にならない。

そこで `cm4_sim` は **受信した mode で振る舞いを切り替える**:

| 受信 mode | cm4_sim の動作 |
|---|---|
| 3（polar velocity） | 位置制御をせずそのまま転送（passthrough）。実機の CM4 の現行動作と同じ |
| 4（position target） | 位置制御ループを回して mode 3 を生成 |

劣化注入は mode によらず**入力側で常に適用**する。これで両構成は次のようになる。

| | 旧構成 | 新構成 |
|---|---|---|
| crane | 位置ループを閉じ mode 3 を送る | mode 4 を送る |
| 経路 | crane → cm4_sim(passthrough) → simulator-cli | crane → cm4_sim(位置制御) → simulator-cli |
| 劣化注入 | cm4_sim 入力側 | cm4_sim 入力側（同一コード経路） |
| 位置ループの位置 | crane（無線がループ内） | CM4（無線がループ外） |

**独立変数は「位置ループをどこで閉じるか」だけ**になり、転送経路・注入点・注入実装が
両者で完全に一致する。旧構成が厳密な「直送」でなくなるが、localhost の UDP 1 ホップ
追加は無線劣化に比べて無視できる。mode による分岐は実機の CM4 にも必要な後方互換
経路なので、シミュレータ専用の仕掛けを増やすことにもならない。

`cm4_sim` の入力側に `--rx-delay-ms` / `--rx-jitter-ms` / `--rx-loss-rate` と
再現用のシードを実装し、両構成を同一条件で走らせて追従誤差・オーバーシュート・
到達時間を比較する。

### simulator-cli 側のスモークテスト

`data/scripts/ibis-chain-smoketest.py` が、実際に `simulator-cli` を起動して
UDP 越しに以下を検証する。

```bash
python3 data/scripts/ibis-chain-smoketest.py [path/to/simulator-cli]
```

1. mode 3 でロボットが動く
2. mode 4 でロボットが停止し、レート制限付き警告が出る
3. 位置が一致している間は破棄警告が出ない（偽陽性が無い）
4. `vision_global_pos` を 1.0 m ずらした指令は破棄され、ロボットが動かない
5. その破棄がレート制限付きで警告として出る

`cm4_sim` を実装する前に simulator-cli 側の契約を固定するためのもの。
既定ポートとは離れたポート（12397 / 50700 / 10097 / 11097）を使うので、
動作中の試合には影響しない。

## 機体モデル（`--ibis-robot-model`）

| 値 | 動き |
|---|---|
| `legacy`（既定） | 指令速度にほぼ遅れず追従する理想の機体。加速度は `ACCELERATION_LIMIT`・`--ibis-acc-*` で制限する |
| `orion` | Orion の Main の制御（500 Hz の加速度制限、旋回則）と、同定した応答（遅れ、方向別の加減速の上限）を再現する |
| `orion8` | `orion` に、8番機だけの速度の漏れ（前後の指令で左右にも動く、およびその逆）を足す。**チームの全機に効く**ので、1台で試すときに cm4_sim の `--body-map` と組で使う |

`orion`・`orion8` は、キックの球速（指令 0.15 で 2.4 m/s、0.25 で 3.7 m/s）、再充電 0.5 秒、
ボールセンサの反応幅（中心から ±35 mm）も実機に合わせる。0.25 を超えるキックは外挿で、
チップキックは `legacy` と同じ。係数と式は `src/amun/simulator/orionmodel.h` が正本。
Vision の周期・欠け・揺れ・遅れは `--realism Orion` で別に指定する。

`legacy` の加速度制限は、以前は指令 1 回ごとに 1/30 秒ぶん進めていた。cm4_sim は 1 kHz で
送るため、制限がほぼ効いていなかった。今は経過時間で進める（1 回の上限は 1/30 秒ぶん）。
1.45 m/s からの制動距離は 0.13 m から 0.29 m になった。

## 既知の忠実度ギャップ

- **機体モデルは 8番機 1 台の記録から同定した。** ほかの機体の個体差は入っていない。
  車輪の脈動、モーターの過熱、電池電圧による変化も入っていない。
- **転がるボールの減速は実機と比べていない。** 実機の記録から決められなかったため、
  値は変えていない。

- **feedback の位置が真値である。** シミュレータの feedback は ground truth を
  そのまま返すため、ノイズも vision 遅延も無い。実機の G474 は
  `vision_based_position` としてタイヤオドメトリと vision を融合した推定値を返す。
  シミュレータ上の位置制御は実機より良く見える。必要ならノイズ注入を追加する。
- **停止は2経路あり、片方は惰走。実機と構造が一致している。** 実機 G474 は
  `sys->stop_flag || stop_emergency || !is_vision_available ||
  elapsed_time_ms_since_last_vision > 500` で `omniStopAll()` に入り
  （`state_func.c:314`）、4輪の電圧を 0 にするだけ（`omni_wheel.c:62`）。CAN フレームは
  duty の float 4 バイトのみでブレーキビットを持たない（`actuator.c:12`）。つまり
  **実機のこの分岐は制動ではなく惰走**。一方 mode 3 で `r = 0` を送った場合は
  `omniMoveIndiv` に入り車輪 PID が効く。シミュレータもこの2経路を再現している。

  | 停止のかけ方 | 経路 | 1.45 m/s からの停止距離 |
  |---|---|---|
  | mode 3 で `r = 0`（加速度制限 4 m/s²） | 車輪 PID（能動制動） | 0.29 m |
  | `STOP_EMERGENCY` / vision 断 | `move_command` を出さない（惰走） | 0.63 m |
  | 指令が届かない | 0.1 s は前の指令のまま → standby（惰走） | 0.76 m |

  **測定は必ず +y 方向で、blue と yellow の両方で取ること。** ロボットの開始位置は
  y = -2.8 付近で、-y は壁、±x は他のロボットに塞がれている。塞がれた向きで測ると
  停止距離が 0.12〜0.40 m の範囲で不規則にばらつき、しかも「それらしい値」に見える。
  両チームで測って一致すれば自由惰走、食い違えば何かに当たっている。測定は
  `data/scripts/ibis-stop-distance.py` にしてあり、両チームの一致も検査する。

  **指令途絶が `STOP_EMERGENCY` より 0.13 m 長いのは正しい。** `SimRobot` は最後の
  指令から 0.1 s 経つまで前の指令を実行し続けるので、その間は駆動力がかかっている。
  `STOP_EMERGENCY` は指令が届いた時点で即座に駆動を切るので、その分だけ短い。
  **ただしこの 0.1 s は実機の 250 ms（`connected_ai` タイムアウト）より短い**ので、
  指令途絶時の惰走距離はシミュレータの方が実機より短く出る。

  残る不確定は1段下で、**duty 0 が空転なのか短絡制動なのかはモータボード側の
  ファームウェアが決める**。これは `G474_Orion_main` にも CM4 側にも無いため、
  惰走距離の絶対値は実機で測るしかない。上の 0.63 m は比較対象であって実機の
  予測値ではない。なお mode 4 が届いた場合の停止だけは能動制動のまま残してある。
  これは実機に対応物が無い「構成ミス」の合図なので、惰走させると発見が遅れるため。
- **feedback の速度は指令が届いたときしか更新されない。** 速度（byte 52/56）は
  `RadioResponse` 由来のキャッシュで、`RadioResponse` は指令が届いたときにしか
  生成されない。一方で位置（byte 44/48）は毎周期 vision から詰め直される。このため
  指令が破棄されている間、**同じパケットの中で位置は新鮮なのに速度は破棄直前の値で
  凍る**。実測ではロボットが約 1.0 s で停止した後も 1.46 m/s を返し続けた。
  「速度が出ているのに位置が動かない」feedback を見たら、ロボットの挙動ではなく
  指令が届いているかをまず疑うこと。`cm4_sim` は位置だけを使ってループを閉じるので
  現状の制御には影響しないが、速度を見る診断は騙される。なお `STOP_EMERGENCY` に
  よる停止では指令自体は届き続けるので、速度は正しく 0 まで減衰する。
- **ボールセンサ・キック状態。** `kick_status` は常に 0。
- **ローカルカメラ。** `cam_server_v3` 相当は無い。`cm4_sim` はカメラ領域を
  ゼロ埋めすること（実機のカメラ未接続時と同じ扱い）。
- **バッテリ電圧・温度等。** 固定値。

## 関連ファイル

- `src/simulator/ibis_protocol.h` — プロトコル定義（framework 側）
- `data/scripts/ibis-chain-smoketest.py` — ibis コマンド経路のスモークテスト
- `data/scripts/ibis-stop-distance.py` — 停止 3 経路の停止距離測定（両チーム一致で検査）
- `src/simulator/simulator.cpp` — `IbisCommandAdaptor` / `IbisFeedbackAdaptor`
- `src/amun/simulator/simulator.cpp` — `handleSimulatorTick()`、feedback 送出
- `Orion_CM4/cm4/bridge/robot_packet.h` — CM4 側パケット定義（要統一）
- `Orion_CM4/doc/control_packet.md` — CM4 側の制御パケット仕様
- `G474_Orion_main/Core/Src/ai_comm.c` — `check_counter` による接続監視
- `crane/crane_sender/src/ibis_sender_node.cpp` — mode 4 送信
- `crane/crane_local_planner/src/visibility_graph_planner.cpp` — 位置目標の生成
