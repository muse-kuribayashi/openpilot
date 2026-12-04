# Muse Pilot for N-BOX

自分の Honda N-BOX Custom（JF3）専用に調整した、openpilot の個人用フォークです。手元の comma four に入れるための配布元として作ったもので、販売や一般配布をするつもりはありません。

変更・検証・実験は、すべて公道ではない私道と私有地の中でやっています。公道で使うためのものではありません。

> **警告**：本フォークに対する一切の変更、検証および実験は、すべて公道ではない私道および私有地内でのみ行われるものである。本ソフトウェアを公道において使用し、または実行することは絶対に行わないこと。詳細は末尾の「安全上の注意」を必ず参照すること。

## インストール

comma four に入れるときは、カスタムソフトウェアのインストール画面で、この URL を入力してください。

https://install.sunnypilot.ai/fork/muse-kuribayashi/mp-nbox-202612

これで、このフォークの `mp-nbox-202612` ブランチが入ります。N-BOX Custom（JF3）専用に調整してあるので、それ以外の車では使わないでください。

## 土台

comma.ai の openpilot、sunnypilot、MVL の Honda フォークの成果の上に成り立っています。

- 土台：sunnypilot の MVL Honda フォーク（ブランチ `sp-honda-202607`、土台の版は 227b53e）
- opendbc は姉妹フォーク [muse-kuribayashi/opendbc](https://github.com/muse-kuribayashi/opendbc) を submodule として参照しています（このフォークが指す版は 4fa9a49d）

## 対象車両と機材

- 車両：Honda N-BOX Custom JF3（2020年式、G・Lターボ Honda SENSING、FF）
- 本体：comma four
- ハーネス：Honda Bosch A
- 車種の固定方法：いまは本体の設定ファイル（CarPlatformBundle）に HONDA_NBOX_2G を記録して、車種を固定して使っています。opendbc 側の指紋表には実車の2020年式ファームウェア版数を追加済みで、コード上は自動で認識できる状態にはなっています。ただ、指紋だけで自動認識できるかは実車ではまだ確認できていないので、確認できたら固定は外すつもりです。

## なぜ調整したか

素の状態で走らせてみたら、問題が2つはっきり出ました。

1. **加減速がぎくしゃくする**：指令が「踏む→ゼロ→踏む」と数秒ごとの塊で切り替わって、ゼロが全体の約46%、マイナス（ブレーキ側）が約51%もありました。原因は2つあって、(a) Honda Bosch の縦制御は PID のゲインが kp・ki ともに 0 で、プランナーの指令をそのまま通す作りになっていること。(b) ガス指令の換算表にゼロ付近の遊びがなく、指令がわずかに正負をまたぐだけで、ガスとブレーキの要求が切り替わってしまうこと。
2. **ハンドルが右へ引っ張られる**：制御中の指令は平均 −9.28° なのに、実舵角は +2.73° で、約12°も開いていました。車線の中央を保てていたのは、自分が 605 回ハンドルに介入して打ち消していたからです。

## 主な変更点

原則として N-BOX（HONDA_NBOX_2G）専用の上書きとして入れていて、他車種の値には触っていません。例外は縦プランナーの2件（車間時間と巡航加減速の上限）で、これはフォーク全体に効きます。

### opendbc 側（姉妹フォーク muse-kuribayashi/opendbc）

| ファイル | 変更 |
|---|---|
| `opendbc/car/honda/values.py` | 車両諸元を車検証の値で確定：車両重量 890→**930 kg**（2020 Custom ターボ FF）、重心比（centerToFrontRatio）を既定 0.5→**0.398**（前軸重 560 kg／後軸重 370 kg から算出） |
| `opendbc/car/honda/fingerprints.py` | 実車の2020年式ファームウェア版数を指紋表に追加（自動認識のコード側の準備） |
| `opendbc/car/honda/interface.py` | N-BOX 専用ブロックで、ガス換算表を作り替え：BP=[0.0, 0.3, 1.2, 2.0] / V=[0, 0, 450, 1300]（0.3 m/s²以下はガス0で惰行、上限を 1600→1300 に引き下げ）。ハンドルの PID を kp 0.6→0.5、ki 0.18→0.12、kf 0.00006→0.0003 に変更 |
| `opendbc/car/honda/carcontroller.py` | ガスを離す方向の指令の段差を 1送信あたり 20 に制限（50Hz送信なので、離す動きがなだらかになる）。上げる方向は元の 60 のまま。ブレーキ要求はガス指令そのものから決まるため、ブレーキの効き始めが遅れることはない |
| `opendbc/car/honda/hondacan.py` | N-BOX 限定で、ガスとブレーキ要求の切り替わり点（min_gas_accel）を速度依存にした：5 m/s 以下は 0.0、10 m/s 以上は −0.2 m/s²（その間は線形）。高速域での弱い減速要求はブレーキを踏まず惰行で受ける（割り込み時に車間を取り戻すための急な減速を避ける狙い） |
| `opendbc/car/honda/eps_lockout_guard.py`（新規）＋ `carstate.py` | N-BOX 限定の EPS ロックアウト番人。操舵状態 2/3 が 10 km/h 超で 1.5 秒続いたら一時故障として操舵要求を落とし、正常に戻っても 3 秒置いてから復帰する（下記の故障パターンへの対策。閾値は実ログ 523,106 サンプルから決めた） |

ハンドル PID の根拠：低速（5.5 m/s 以下）での追従誤差は、速い振動ではなく周期12〜19秒の遅い漂いが支配的で、誤差の95%点は約10°ありました。効いていなかった前方補償（kf）を上げて、過敏な比例・積分を下げています。

### openpilot 側（このフォーク）

| ファイル | 変更 |
|---|---|
| `selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py` | 車間時間：relaxed で 1.75秒→**3.0秒**（日本の推奨車間に合わせた所有者の決定。40 km/h で約33 m、100 km/h で約83 m。停止余裕6 m と減速分の計算は別に効く）。巡航の減速下限を −1.2→−0.9 m/s² に変更（この2件はフォーク全体に効く） |
| `selfdrive/controls/lib/longitudinal_planner.py` | 巡航の加減速上限を [1.6, 1.2, 0.8, 0.6]→[1.15, 0.9, 0.65, 0.5] に引き下げ（フォーク全体）。加えて N-BOX では personality を relaxed に固定し、パラメータ初期化で standard（車間 1.45 秒）へ黙って戻る事故を防ぐ。同じく N-BOX 限定で、減速側の指令の下限を −2.0 m/s² に制限する |
| `selfdrive/modeld/modeld.py` | 横方向の指令曲率に平滑化を入れた（LAT_SMOOTH_SECONDS 0.0→**1.0 秒**）。モデルの進路指令に含まれる周期12〜19秒の揺れを、指令の段階で穏やかにする |
| `sunnypilot/modeld_v2/modeld.py` | ダウンロードモデルの横平滑化にもフォーク側の下限 **1.0 秒** を効かせる（モデルが持つ上書き値が 1.0 秒未満でも 1.0 秒に切り上げる）。モデル比較の条件を揃えるため |
| `selfdrive/car/cruise.py` | N-BOX では、Experimental Mode でも初期設定速度の下限を通常どおり **40 km/h** にする（既定の 105 km/h 化を無効化。下記の件へのコード側の対策） |
| `sunnypilot/selfdrive/car/interfaces.py` | N-BOX では EnforceTorqueControl（汎用トルク値への差し替え）と DynamicExperimentalControl（走行中の実験縦制御への自動切替）を無効化する。実測調整済みの横 PID が唯一の経路になる |
| `system/tailscale/ensure_tailscale.sh` ＋ `launch_chffrplus.sh` | Tailscale のログイン状態を /data 配下に固定し、ソフトウェア更新のたびにログアウトして再認証が必要になる問題を防ぐ |
| `selfdrive/ui/mici/onroad/augmented_road_view.py` ほか | 画面の縁グロー表示を追加（パラメータ `BlinkerBrakeEdgeGlow`、既定オン、設定画面から切り替え可）：ウインカーに合わせて左右の縁がオレンジに点滅し、ブレーキ（ペダルまたは −1.0 m/s² 以上の減速）で上下の縁が赤く光る |

車間の根拠：調整前の実測では、混雑路での実際の車間時間の中央値が 1.58 秒しかありませんでした。

## 実車で分かったこと

ここに書く検証は、すべて公道ではない私道と私有地の中で、実験として行ったものです。公道で検証したものは含まれていません。

### TJA（低速でもハンドルを切る機能）はこの車では使えない

- TJA の印（STEER_DOWN_TO_ZERO）を付けると、速度に関係なくハンドルがまったく動かなくなりました（2026-12-02 夜の試走1回目、25〜45 km/h）。
- 車へ送ったフレームを、正常だった前夜と1ビットずつ比べてみたら、違っていたのはその印の1ビットだけでした。指令自体は正常に出続けていて、画面のバーが振り切れたのは、車が従わないために誤差が溜まったせいです。
- 結論：**JF3 の EPS は、この印の付いた操舵フレームを丸ごと無視します**。この方式の TJA はこの車では成立しないので、印は入れていません。
- なお通常のフレームでは最低速度の設定が 0 なので、低速でも指令自体は出ます。渋滞での動きは今後の検証対象です。

### クルコンを入れたら設定速度が 105 km/h になった件

- 原因は本体のコードで特定できました。`selfdrive/car/cruise.py` の `initialize_v_cruise` は、Experimental Mode が ON（で動的切替なし）のとき、初期設定速度の下限を定数 `V_CRUISE_INITIAL_EXPERIMENTAL_MODE = 105` にして、`clip(現在速度, 105, 145)` で初期化します。通常モードの下限は 40 です。
- 実測でも、車速 35 km/h と 43 km/h のどちらでも、SET を押した瞬間に設定速度が 105 になりました（車両側の表示にも 105 が出ます）。
- 対策は2段構えで、本体の設定で Experimental Mode を OFF に固定し（2026-12-02）、さらにコード側でも、N-BOX では実験モードでも下限を 40 km/h にしました（2026-12-03）。

### LKAS の故障パターンと番人

- 2026-12-01 と 2026-12-03 の実車で、同じ型の故障が2回起きました。操舵状態が短く 2 を経て 3 に約60秒居座り、その間 EPS は操舵を受け付けないのに openpilot は要求を出し続けて、最後に故障がラッチし、再始動するまで約17分間、操舵支援が止まるというものです。走行ログをフレーム単位で解析して、調整（PID など）が原因ではないことは確認済みです。
- 対策として、上記の EPS ロックアウト番人を入れました（2026-12-03）。ただ「要求を落とせば状態 3 が解けるか」は、まだ未検証の仮説のままで、次に再発したときに判定します。

### 試走の記録

- 2026-12-02 夜：TJA の検証と、縦の調整の初回確認。設定の控え（下記の CarParams の件）のせいで条件が揃わない走行があり、控えを消す手順が必須になりました。
- 2026-12-03 テスト運転：1回目（平滑化なし）と2回目（平滑化 1.0 秒あり）を、同じ物差しで比べました。介入率は1回目の 0.654 に対して2回目は **0.236**、手放し区間の操舵誤差の95%点は 3.14°→**2.1°**、高速区間（54〜74 km/h）の介入率は 0.039 まで下がりました。一方で、指令側の揺れ（周期約13.8秒）そのものは残っています。消えたわけではありません。

## 現在の検証状況（2026-12-03 時点）

- 走行モデルの比較を始めています。候補の TCPMV3 を本体にダウンロードして有効化してあります（これは本体側の設定で、フォークのコードではありません）。標準モデル（CD210）とは、同一のテスト運転条件・同じ物差しで比べていきます。戻すときは、有効モデルの記録を消すだけです。
- タイヤの剛性係数（tireStiffnessFactor）は未設定（既定のまま）です。テスト運転のログからの推定はばらつき 22.5% で、収束基準（±20%）に入りませんでした。下手な値を入れて横の動きを崩したくないので、保留しています。
- 本体の取り付け角度（マウント）が走行ごとに少しずつずれて、2026-12-03 のテスト運転では較正 pitch が約10°まで増えました。固定方法の見直し（楔の調整）と、平坦な場所での較正のやり直しが前提になります。

## 更新の仕組みと運用

- 本体の更新係は、このフォークの `mp-nbox-202612` を配布元として見ています。ここへコミットを送れば、本体は次回のチェック（約1.5時間ごと、または手動の合図）で取り込んで、再起動で切り替わります。
- 2026-12-02 に実証済み：フォークへ送った版を本体が取り込み、切り替え後にもう一度チェックさせても「更新なし」になりました。以前のように、時間が経つと設定が勝手に元へ戻ることは起きていません。
- **注意（CarParams の控え）**：本体は車両設定を `/data/params/d/CarParams*` に控えて使い回します。values.py や interface.py のような車両設定に効く変更を送ったときは、本体側でこの控えを消して再起動しないと、実車は古い設定のまま走ります。この README のような文書だけの変更では不要です。
- 調整の進め方は「走行ログの実測→1回に1グループだけ変更→同じ物差しで再測定→結果を記録」の繰り返しです。安全側の上限（加減速のハードな制限）は勝手に広げません。
- 上流（MVL フォーク）の新しい版を取り込みたいときは、このフォークへ意図的に取り込みます。自動では混ざりません。

## 安全上の注意

> **【重要】使用場所の制限および免責**
>
> 本フォークに対する一切の変更、検証および実験は、公道（道路交通法に定める道路その他一般交通の用に供する一切の場所をいう）ではなく、私道および私有地内においてのみ実施されるものである。本ソフトウェアを公道において使用し、または実行することは、理由のいかんを問わず、絶対に行ってはならない。
>
> 本ソフトウェアの使用、実行、改変または配布に起因し、またはこれらに関連して生じた一切の損害（人身事故、物損、車両の損傷、第三者に対する損害、逸失利益、その他一切の直接的または間接的な損害を含む）について、作者は、その原因のいかんを問わず、一切の責任を負わない。本ソフトウェアを利用する者は、本項の内容を理解し、同意したうえで利用するものとする。

- これは運転支援であって、自動運転ではありません。運転者が常に周囲を見て、すぐに介入できる態勢でいることが前提で、このフォークの調整はその前提を変えるものではありません。
- モデルやパラメータの変更は、私有地内の見通しのよい場所で、少しずつ確認しながら行ってください。挙動に違和感があれば、すぐに支援を切って通常の運転に戻ること。
- 公道での使用は、上記のとおり絶対に行わないこと。本フォークの変更・検証・実験は、すべて私道および私有地内でのみ行います。

## 既知の制限

- 指紋だけでの車種の自動認識は実車未確認です（現在は CarPlatformBundle で固定）。
- 指令側の揺れ（周期12〜19秒）は平滑化で実用上は大きく減りましたが、発生源であるモデルの進路生成そのものは残っています。モデル比較で切り分けます。
- TJA 方式の低速操舵はこの車では使えません（上記）。
- マウントの固定が弱く、較正がずれやすいです（上記）。

## クレジット

comma.ai の openpilot、sunnypilot、MVL の Honda フォークの成果の上に成り立っています。

## Licensing

sunnypilot is released under the [MIT License](LICENSE). This repository includes original work as well as significant portions of code derived from [openpilot by comma.ai](https://github.com/commaai/openpilot), which is also released under the MIT license with additional disclaimers.

The original openpilot license notice, including comma.ai’s indemnification and alpha software disclaimer, is reproduced below as required:

> openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.
>
> Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.
>
> **THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
> YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
> NO WARRANTY EXPRESSED OR IMPLIED.**

For full license terms, please see the [`LICENSE`](LICENSE) file.
