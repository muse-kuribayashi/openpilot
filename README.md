# Muse Pilot for N-BOX

Honda N-BOX Custom（JF3）専用に調整した openpilot の個人用フォーク。所有者 Mo の comma four 本体の配布元として使うために作ったもので、市販・配布を目的としない。

## 対象車両と機材

- 車両：Honda N-BOX Custom JF3（2020年式、G・Lターボ Honda SENSING）
- 本体：comma four
- ハーネス：Honda Bosch A
- 車両の固定方法：本体の設定ファイル（CarPlatformBundle）に HONDA_NBOX_2G を記録して車種を固定している。このフォークでも自動判別はできない（カメラのファームウェアしか照合できないため）ので、この設定が前提になる。

## 土台

- sunnypilot の MVL Honda フォーク（ブランチ `sp-honda-202607`、土台の版は 227b53e）
- opendbc は姉妹フォーク [muse-kuribayashi/opendbc](https://github.com/muse-kuribayashi/opendbc) を submodule として参照する

## なぜ調整が必要だったか（実車ログの実測）

素の状態で走らせたところ、2つの問題がはっきり出た。

1. **加減速がぎくしゃくする**：指令が「踏む→ゼロ→踏む」と数秒ごとの塊で切り替わり、ゼロが全体の約46%、マイナス（ブレーキ側）が約51%を占めた。構造的な原因は2つ。(a) Honda Bosch の縦制御は PID のゲインが kp・ki ともに 0 で、プランナーの指令をそのまま通す作り。(b) ガス指令の換算表にゼロ付近の遊びがなく、指令がわずかに正負をまたぐだけでガスとブレーキ要求が切り替わる。
2. **ハンドルが右へ引っ張られる**：制御中の指令平均 −9.28° に対して実舵角は +2.73° で、約12°の開きがあった。車線中央を保てていたのは、運転者が 605 回ハンドルに介入して打ち消していたため。

## 調整内容（2026-12-02）

すべて N-BOX 専用の上書きとして入れ、他車種の値には触れていない。

### opendbc 側（姉妹フォーク muse-kuribayashi/opendbc）

| ファイル | 変更 |
|---|---|
| `opendbc/car/honda/interface.py` | ガス換算表を作り替え：BP=[0.0, 0.3, 1.2, 2.0] / V=[0, 0, 450, 1300]（0.3 m/s²以下はガス0で惰行、上限を 1600→1300 に引き下げ）。ハンドルの PID を kp 0.6→0.5、ki 0.18→0.12、kf 0.00006→0.0003 に変更。縦の加速度の下限を −2.0 m/s² に設定 |
| `opendbc/car/honda/carcontroller.py` | ガスを離す方向の指令の段差を 1送信あたり 20 に制限（50Hz送信なので、離す動きがなだらかになる）。上げる方向は元の 60 のまま。ブレーキ要求はガス指令そのものから決まるため、ブレーキの効き始めが遅れることはない |
| `opendbc/car/honda/values.py` | **変更なし**。TJA の印（下記）を入れない判断を確定したため、元のままにしてある |

ハンドル PID の根拠：低速（5.5 m/s 以下）での追従誤差は速い振動ではなく、周期12〜19秒の遅い漂いが支配的で、誤差の95%点は約10°だった。効いていなかった前方補償（kf）を上げ、過敏な比例・積分を下げた。

### openpilot 側（このフォーク）

| ファイル | 変更 |
|---|---|
| `selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py` | 車間時間：relaxed で 1.75秒→**3.0秒**（日本の推奨車間に合わせた所有者の決定。40 km/h で約33 m、100 km/h で約83 m。停止余裕6 m と減速分の計算は別に効く）。MPC の減速上限を −1.2→−0.9 m/s² に変更 |
| `selfdrive/controls/lib/longitudinal_planner.py` | 巡航の加減速上限を [1.6, 1.2, 0.8, 0.6]→[1.15, 0.9, 0.65, 0.5] に引き下げ |

車間の根拠：調整前の実測では、実際の車間時間の中央値は混雑路で 1.58 秒しかなかった。

## 実車検証で判明したこと

### TJA（低速でもハンドルを切る機能）はこの車では使えない

- TJA の印（STEER_DOWN_TO_ZERO）を付けると、速度に関係なくハンドルが全く動かなくなった（2026-12-02 夜の試走1回目、25〜45 km/h）。
- 車へ送ったフレームを、正常だった前夜と1ビットずつ比べたところ、違いはその印の1ビットだけだった。指令自体は正常に出続けていた（画面のバーが振り切れたのは、車が従わないため誤差が溜まったもの）。
- 結論：**JF3 の EPS は、この印のついた操舵フレームを丸ごと無視する**。この方式の TJA はこの車では成立しないため、印は入れていない。
- なお通常のフレームでは最低速度の設定が 0 のため、低速でも指令自体は出る。渋滞での動きは今後の検証対象。

### クルコン投入で設定速度が 105 km/h になる件

- 原因は本体のコードで確定した。`selfdrive/car/cruise.py` の `initialize_v_cruise` は、Experimental Mode が ON（かつ動的切替なし）のとき、初期設定速度の下限を定数 `V_CRUISE_INITIAL_EXPERIMENTAL_MODE = 105` にし、`clip(現在速度, 105, 145)` で初期化する。通常モードの下限は 40。
- 実測：車速 35 km/h と 43 km/h の両方で、SET を押した瞬間に設定速度が 105 になった（車両側の表示にも 105 が出る）。
- 対策：**本体画面で Experimental Mode を OFF にする**。下限が 40 になり、40 km/h 以上では現在速度そのままになる。縦制御は Alpha Longitudinal 側の ACC 型制御が担い、このフォークの調整はそちら向け。コード側は変えていない。

### 試走の記録（2026-12-02 夜）

- 1回目（21:26〜21:37）：前半は較正が終わっておらず介入不可。後半は TJA の印が実効化していたため操舵ゼロ（上記の検証につながった）。縦は少し穏やかになったが、まだ段つき感が残った。
- 2回目（21:54〜）：設定の控え（下記の CarParams の件）のため、1回目と同じ条件のまま走ってしまった。この反省から控えの削除手順が必須になった。

## 更新の仕組みと運用

- 本体の更新係は、このフォークの `sp-honda-202607` を配布元として見る。ここへコミットを送れば、本体は次回のチェック（約1.5時間ごと、または手動の合図）で取り込みを済ませ、再起動で切り替わる。
- 2026-12-02 の実証：フォークへ送った版を本体が取り込み、切り替え後に再度チェックさせても「更新なし」になったことを確認済み。以前のように、時間の経過で設定が勝手に元へ戻ることは起きない。
- **注意（CarParams の控え）**：本体は車両設定を `/data/params/d/CarParams*` に控えて使い回す。values.py や interface.py のように車両設定に効く変更を送ったときは、本体側でこの控えを消して再起動しないと、実車は古い設定のまま走る。README だけのような文書変更では不要。
- 調整ファイルの控えと再適用スクリプトは、本体の `/data/local_mods/` と、Muse 側の `~/workspace/comma-four-data/tuning-20261202/` に保管してある。
- 上流（MVL フォーク）の新しい版を取り込みたいときは、このフォークへ意図的に取り込む。自動では混ざらない。

## 既知の制限・今後の検証

- 本体の取り付け角度（マウント）の固定方法が弱く、較正の前提がずれやすい。較正は平坦な場所でやり直すのが前提。
- 走行モデルは標準のまま。モデルの比較は、制御側の調整が落ち着いてから1つずつ同じ通勤路で測る。
- 次回の走行で確認すること：再生成された車両設定に TJA の印が無いこと、低速の操舵誤差（95%点、調整前 約10°）、車間時間の中央値（目標 3.0 秒、調整前 1.58 秒）、設定速度を超える加速の有無、体感の段つき感。

## クレジット

comma.ai の openpilot、sunnypilot、MVL の Honda フォークの成果の上に成り立っている。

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
