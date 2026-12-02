# N-BOX Muse Pilot

Honda N-BOX Custom（JF3）専用に調整した openpilot フォーク。Mo の個人用プロジェクトで、自宅の comma four 本体の配布元として使う。

## 車両

- Honda N-BOX Custom JF3（2020年式、G・Lターボ Honda SENSING）
- comma four + Honda Bosch A ハーネス

## ベース

- sunnypilot の MVL Honda フォーク（ブランチ `sp-honda-202607`、土台は 227b53e）
- 車両の固定は本体側の設定（CarPlatformBundle = HONDA_NBOX_2G）で行う

## 調整内容（2026-12-02、実車ログの実測に基づく）

- ハンドル制御：低速の追従の遅い漂い（周期12〜19秒、誤差95%点 約10°）に対して調整（kp 0.5 / ki 0.12 / kf 0.0003、N-BOX専用）
- アクセル：ガス表を作り替え（0.3 m/s²以下はガス0で惰行、上限 1600→1300）、ガスを離すときの下向き段差を 20/送信（50Hz）に制限
- 車間：relaxed で 3.0 秒（日本の推奨車間に合わせた。40 km/h で約33 m）
- 加減速の上限を引き下げ（巡航 [1.15, 0.9, 0.65, 0.5]、MPC の減速側 −0.9、N-BOX の下限 −2.0 m/s²）

## 判明したこと（実車検証で確定）

- **TJA（STEER_DOWN_TO_ZERO）はこの車では使えない**：その印のついた操舵フレームは JF3 の EPS が丸ごと無視する（正常時と異常時で、送信フレームのビット差がその1ビットだけだったことで確定）。このフォークにはフラグを入れていない。
- **クルコン投入で設定速度が 105 km/h になる件**：Experimental Mode が ON のとき、初期設定速度の下限が 105 になる仕様（`selfdrive/car/cruise.py` の定数 `V_CRUISE_INITIAL_EXPERIMENTAL_MODE`）。通常モードの下限は 40。対策は本体画面で Experimental Mode を OFF にすること。コード側は変えていない。

## 更新の仕組み

- 本体の更新係はこのフォークの `sp-honda-202607` を見る。ここへコミットを送れば、本体は次回のチェック（約1.5時間ごと）＋再起動で取り込む。
- CarParams に効く変更（values.py / interface.py など）を送ったときは、本体側の CarParams の控え（`/data/params/d/CarParams*`）を消して再起動しないと実車に反映されない（2026-12-02 の教訓）。
- 調整ファイルの控えと再適用スクリプトは本体の `/data/local_mods/` と、Muse 側の `~/workspace/comma-four-data/` にもある。
- opendbc は姉妹フォーク [muse-kuribayashi/opendbc](https://github.com/muse-kuribayashi/opendbc) を submodule として参照する。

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
