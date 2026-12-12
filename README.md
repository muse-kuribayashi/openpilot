<div align="center">

# 🚐 Muse Pilot for N-BOX

### いつものN-BOXを、もっと穏やかに。もっと自分らしく。

**Honda N-BOX Custom JF3のためだけに、一台の車と向き合いながら育てている運転支援です。**

![Car](https://img.shields.io/badge/Honda-N--BOX%20Custom%20JF3-2f6f8f?style=for-the-badge)
![Device](https://img.shields.io/badge/comma-four-222222?style=for-the-badge)
![Gap](https://img.shields.io/badge/%E8%BB%8A%E9%96%93-3.0%E7%A7%92-3d8b6d?style=for-the-badge)
![License](https://img.shields.io/badge/License-MIT-777777?style=for-the-badge)

</div>

---

## これは何？

Muse Pilot for N-BOXは、comma.aiの[openpilot](https://github.com/commaai/openpilot)とsunnypilotを土台に、**2020年式 Honda N-BOX Custom ターボ（JF3）一台専用**に調整した個人プロジェクトです。

目指しているのは、速さでも派手さでもありません。

> 前の車と無理に張り合わない。
> 車線の真ん中を、じわっと気持ちよくたどる。
> アクセルとブレーキを、できるだけ静かに使う。

「上手な人が、余裕を持って運転している感じ」を目標に、実際の記録を読み返しては少しずつ直しています。

> [!WARNING]
> これは販売品でも、誰の車でも使える完成品でもありません。自動運転でもありません。公道での使用を想定したものではなく、運転者が常に周囲を見て、いつでも操作を引き継げることが前提です。詳しくは[安全上の注意](#安全上の注意)を必ず読んでください。

## いいところ

### 🌿 3秒の、ゆったりした車間

前の車へ近づきすぎないよう、車間は**3.0秒**を基本にしています。

時速40kmなら約33m、時速100kmなら約83m。割り込みや前の車の小さな速度変化に慌てて反応するより、少し余裕を持って流れに合わせることを大切にしています。

### 🎯 いちばん大切なのは、速度を乱さないこと

前の車が近づいてきたら、まずアクセルをゆるめて自然に減速します。それでも足りないときだけ、ゆっくりブレーキを使います。

前の車が加速したときも、ぴったり張り付くように追いかけません。余裕を残しながら、少し遅れて自然についていく調整を目指しています。前が空いたときは、設定した速度へ静かに戻ります。

### 🛣️ 直線と緩やかなカーブを、落ち着いて

得意なのは、直線と緩やかなカーブで車線の中央を穏やかにたどることです。細かくハンドルを動かし続けるより、少しずつ位置を整える動きを優先しています。

きついカーブを無理に曲がり切ることは目標にしていません。そういう場面は、運転者が曲がる前提です。

### 🚙 N-BOXのことを、ちゃんと知っている

「だいたい似た車」の数字ではなく、このN-BOXの車検証と実際の記録に合わせています。

- 車両重量：**930kg**
- 前後の重さのバランス：前560kg／後370kgから算出
- 車種は手で固定しなくても、車自身の情報から認識
- 実験モードでも、設定速度がいきなり105km/hにならないよう対策済み

### 🔊 日本語で知らせる

大切な案内は、日本語の音声で聞き取りやすくしています。画面だけを見続けなくても、何が起きているか分かりやすくするための工夫です。

### 📊 勘ではなく、記録で直す

「なんとなく良さそう」では変更しません。

1. 実際の記録で、困っている場面を見つける
2. 一度に直すのは、原則として一つのことだけ
3. 送る前に自動チェックを通す
4. 同じ物差しで、良くなったか悪くなったかを比べる

うまくいかなかった調整は、惜しまず戻します。数字が良くても、乗っていて気持ち悪ければ採用しません。

## 2つの走り方

| モード | どんな感じ？ |
|---|---|
| **実験モード OFF** | これまで積み重ねてきた、落ち着いた基本の走り方 |
| **実験モード ON** | 所有者の穏やかな運転記録も参考に、車間の詰め方や速度の戻し方をさらに整えた走り方 |

どちらでも車間3.0秒と、加減速の安全側の上限は勝手に広げていません。新しい調整で違和感が出たら、まず実験モードを切れるようにしてあります。

## Muse JP e2e Modelについて

このプロジェクトでは、標準の運転モデルの表示名を **Muse JP e2e Model** としています。

名前はこのN-BOXプロジェクトのためのものですが、モデルそのものを新しく学習させたわけではありません。中身は土台に含まれる **CD210** で、その見た道や前の車への反応を、N-BOXに合うよう周りで丁寧に整えています。ここは格好をつけず、正直に書いておきます。

## 対象はこの一台だけ

| 項目 | 内容 |
|---|---|
| 車 | Honda N-BOX Custom JF3（2020年式、G・Lターボ、Honda SENSING、FF） |
| 本体 | comma four |
| ハーネス | Honda Bosch A |
| 姉妹プロジェクト | [muse-kuribayashi/opendbc](https://github.com/muse-kuribayashi/opendbc) |

同じJF3でも、年式・グレード・装備が違えば同じように動くとは限りません。他の車での動作は確認しておらず、対応も約束していません。

## いまの状態

**開発中です。**

直線や低速での落ち着きはかなり良くなり、車間の取り方も少しずつ自然になってきました。一方で、最新の調整にはまだ確認待ちのものがあります。

まだ十分に確かめられていない場面もあります。

- 乾いた道での長い渋滞
- 強いブレーキが必要な場面
- 急な下り坂
- 雨の日の細かな動き
- 夏の暑さの中での長時間使用

前の車の認識はカメラ映像だけに頼っています。見えにくい天気や、車線が薄い場所では限界があります。低速でハンドルを切らせる一部の方式も、このJF3では車側が受け付けないことを確認済みのため使っていません。

「完成しました」とは言いません。一台のN-BOXを、少しずつ気持ちよくしていく途中経過そのものが、このプロジェクトです。

## インストールについて

これは所有者のcomma fourへ配るための場所でもあります。

```text
https://install.sunnypilot.ai/fork/muse-kuribayashi/mp-nbox-202612
```

ただし、一般向けの配布やサポートは行っていません。対象と違う車には入れないでください。入れたことで起きたことへの保証もありません。

<details>
<summary><strong>少しだけ詳しい話</strong></summary>

### 土台

comma.aiのopenpilot、sunnypilot、そしてMVLのHondaフォークの成果の上に成り立っています。上流の新しい版は自動では混ざらず、内容を見てから意図的に取り込みます。

### 調整してきたこと

- アクセルとブレーキが細かく切り替わらないようにする
- 遠くの前の車の小さな見え方の揺れで、加速を急に止めないようにする
- 直線と緩やかなカーブで、中央へ戻る動きを穏やかにする
- 車側のハンドル支援が一時的に受け付けなくなったとき、無理に要求し続けないようにする
- 画面や記録の無駄な処理を減らし、本体に余裕を持たせる
- 送る前のチェックで、部品同士の食い違いや読み手の増えすぎを見つける

### 更新の注意

車両設定に効く変更では、comma four側に残った古い車両設定の控えが使われ続けることがあります。その場合は控えを消して再起動し、次の記録で新しい設定になっているかまで確認します。READMEだけの変更では不要です。

</details>

## 安全上の注意

> **使用場所の制限および免責**
>
> 本ソフトウェアは、公道（道路交通法に定める道路その他一般交通の用に供する一切の場所をいう）での使用を想定したものではない。本ソフトウェアを公道において使用し、または実行することは、理由のいかんを問わず、絶対に行ってはならない。
>
> 本ソフトウェアの使用、実行、改変または配布に起因し、またはこれらに関連して生じた一切の損害（人身事故、物損、車両の損傷、第三者に対する損害、逸失利益、その他一切の直接的または間接的な損害を含む）について、作者は、その原因のいかんを問わず、一切の責任を負わない。本ソフトウェアを利用する者は、本項の内容を理解し、同意したうえで利用するものとする。

- これは運転支援であって、自動運転ではありません。
- 運転者が常に周囲を見て、すぐに介入できる態勢でいることが前提です。
- 挙動に違和感があれば、すぐに支援を切って通常の運転に戻ってください。
- 対象と違う車、確認していない装備、見通しの悪い条件では使わないでください。

## クレジット

comma.aiのopenpilot、sunnypilot、MVLのHondaフォーク、そしてオープンソースで知見を共有してくださっている皆さんの成果の上に成り立っています。ありがとうございます。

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
