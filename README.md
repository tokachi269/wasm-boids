[![Ask DeepWiki](https://deepwiki.com/badge.svg)](https://deepwiki.com/tokachi269/wasm-boids)

<img width="1988" height="1256" alt="image" src="https://github.com/user-attachments/assets/6c54ca49-f834-404c-9ab2-c8d31f99154e" />

[デモ](https://tokachi269.github.io/wasm-boids/)

# wasm-boids 🐟

本プロジェクトは、階層的Boidアルゴリズムと、局所相互作用から三次元の回転魚群が生じる研究を参考にしたリアルタイムシミュレーションです。

Boidsの分離・整列・凝集を基礎に、視野、少数近傍、近傍記憶、捕食者応答、旋回・姿勢制御を組み合わせています。論文実装の忠実な再現ではなく、魚群らしい集団運動、数万匹規模での実行、変更後の再現性を同時に扱うための独自実装です。

C++でシミュレーションを計算し、WebAssemblyの線形メモリに保持した位置・速度・姿勢をJavaScriptのtyped array viewから参照します。描画はThree.jsの `InstancedMesh` / LODが担当します。

| 項目 | 内容 |
| --- | --- |
| シミュレーション | C++ / WebAssembly |
| 描画 | Three.js / InstancedMesh / LOD |
| 対象 | 三次元魚群、数万匹規模 |
| 主な設計 | 局所相互作用、空間階層、近傍キャッシュ、SoA、空間順reorder |

## 操作方法

**PC:** 左ドラッグで回転、右ドラッグまたは Shift + 左ドラッグで平行移動、ホイールでズーム。

**スマートフォン / タブレット:** 1本指ドラッグで回転、2本指ドラッグで平行移動、ピンチでズーム。

## シミュレーション

### 基本モデル

各個体は、視野と距離の条件を満たす少数の近傍から分離・整列・凝集の影響を受けます。通常の群泳に全個体の重心や平均方向は使用しません。

1個体の操舵は、概ね次の要素から構成されます。

| 要素 | 役割 |
| --- | --- |
| 分離 | 近すぎる個体から離れる |
| 整列 | 近傍の進行方向へ揃える |
| 向きのゆらぎ | 仲間とは無関係に曲がり具合がゆらぐ。1匹の魚の軌跡を解析した [Gautrais et al. (2009)](https://doi.org/10.1007/s00285-008-0198-7) に基づく |
| 加速と惰性 | 尾を振る間だけ加速し、残りは水の抵抗で遅くなる。向きは主に尾を振る間に変える。[Calovi et al. (2018)](https://doi.org/10.1371/journal.pcbi.1005933) の観察に基づく |
| 凝集 | 近傍側へ寄る |
| 近距離反発 | 魚体寸法を基準に重なりを避ける |
| 捕食者応答 | 捕食者から逃避し、脅威状態を更新する |
| 群れへの引力 | 追跡している最寄りの群れの中心へ、近傍が薄い個体や、仲間が片側にしかいない縁の個体ほど強く引かれる。種ごとの `schoolSize` の数の仲間が見えれば引かれない |
| 復帰 | 仲間がほとんど見えないはぐれた個体だけが、遠くの仲間を探して戻る |

回転、移動、分裂を直接作る力は持ちません。いびつな輪、帯、分裂と合流は、これらの規則と係数の結果として現れます。基になる考え方は、局所相互作用だけで大きな回転群が生じることを示した Ito & Uchida (2022, [doi:10.7566/JPSJ.91.064806](https://doi.org/10.7566/JPSJ.91.064806)) です。

魚の規則ではなく舞台装置として、群れを画面内へ留める遊泳域と、低頻度の自発的な驚きを加えています。

### 近傍選択と近傍記憶

各個体が参照する近傍数は `maxNeighbors` で制限します。近傍は毎フレーム完全に選び直すのではなく、個体IDと経過時間を持つキャッシュとして保持します。

保持中の近傍は各stepで検証し、無効または寿命切れになった要素を取り除きます。不足した分だけleaf内または周辺の空間検索から補充します。記憶中の寄与は経過時間に応じて減衰します。

近傍のidentityにはphysical indexとは別のstable IDを使用します。これにより、物理配列を並べ替えても同じ個体への参照を維持できます。

### 群れ全体の追跡

空間階層のleafを粗い格子に集め、魚のいる格子が隣り合って続いている範囲を1つの群れとして追跡します。離れて泳ぐ群れは別々に数えます。

| 局所相互作用 | 群れ全体の追跡 |
| --- | --- |
| 分離・整列・凝集 | small / school cluster |
| 視野・距離・近傍記憶 | 群れ中心・半径・追跡状態 |
| 近距離反発 | 捕食者の追跡先 |
| 捕食者への直接反応 | デバッグ表示・カメラ基準 |

clusterは群れ全体の状態推定に使います。群泳規則への影響は、近傍が薄い個体が最寄りのschool clusterへ引かれる力に限ります。

### 捕食者

通常魚は `predatorAlertRadius` 内の捕食者を検知し、逃避方向と脅威状態を更新します。捕食者の現在位置ではなく、直近の進路からの距離で脅威を測ります。脅威は近傍へ減衰しながら伝わり、整列を通じて逃げる向きも広がります。脅威は時間とともに減衰し、逃避中は通常の群泳より回避を優先します。

脅威が去ったあとも恐怖は数秒残り、孤立した魚は見えている大きな群れへ急いで戻ります。恐怖は仲間に囲まれるとすぐ収まります。仲間の存在が恐怖を弱める性質は、ゼブラフィッシュで報告されています（Faustino et al. 2017, [doi:10.1038/srep44329](https://doi.org/10.1038/srep44329)）。

捕食者側は対象の追跡と休止状態を持ちます。通常魚の局所相互作用とは別経路で処理します。

### 運動と姿勢

相互作用から得た操舵を速度と位置へ反映し、姿勢を更新します。

姿勢制御は主に次の要素から構成されます。

- 目標方向への回転応答
- 回転トルク（角速度を持ち続け、目標へ徐々に近づける）
- 旋回角速度の上限
- 水平化トルク
- 巡航速度と、脅威に応じた逃避速度
- 遊泳域の外縁で、見えている仲間のまとまりごとに中心へ戻す操舵。主役のイワシは `swimRange` を狭くして種全体の重心を中央に留め（分かれた群れ同士は引き寄せない）、ほかの種がその周りを泳ぐ

操舵は進む向きだけを決め、速さは独立に目標値へ近づけます。そのため速度を変えても、旋回や群れの調整をやり直す必要はありません。`maxTurnAngle` は速さに依存しない角速度上限で、脅威を受けた間だけ引き上げます。

時間に意味を持つ状態は経過時間を基準に更新します。近傍寿命、脅威・ストレスの減衰、cluster追跡などが該当します。tree rebuild、leaf再収集、reorderなどの保守処理は物理状態とは分離し、所定のframe間隔で実行します。

### 1ステップの処理

概ね次の順序でシミュレーションを進めます。clusterはデバッグ表示と、捕食者が狙う群れの選択に使用します。

| 順序 | 処理 |
| ---: | --- |
| 1 | `dt` を検証・制限し、シミュレーション時刻を進める |
| 2 | 現在のread bufferを参照して、近傍相互作用、捕食者応答、速度・位置・姿勢を計算する |
| 3 | 次状態をwrite bufferへ書き、read / write bufferをswapする |
| 4 | 3 frameごとに、蓄積した経過時間を使ってsmall clusterとschool clusterを更新する |
| 5 | 所定のframe間隔でleaf cacheの再収集、treeの再構築、空間順reorderを行う |
| 6 | 1 frameあたりの処理量を制限しながらtreeのsplit / mergeを進める |

この順序により、1ステップ中の全個体は同じ時点の状態を参照します。treeやreorderの保守頻度は描画負荷に応じて下がる一方、近傍寿命やcluster追跡など挙動上の時間は実際の経過時間で扱います。

## 大規模化

### 近傍探索

個体群を空間的なunitへ分割し、leafを近傍探索の基本単位とします。
各個体は同一leafを中心に少数の近傍を保持し、不足した場合のみ周辺のleafを検索します。

相互作用では、各個体が参照する近傍数を `k` とすると、主な計算量は

$$
O(Nk)
$$

です。`k` には `maxNeighbors` による上限があるため、毎frameの相互作用と運動更新は個体数に対してほぼ線形に増加します。

空間階層は定期的に再構築し、この処理にはおおよそ $O(N \log N)$ のコストがあります。

| 処理 | 計算量の目安 | 実装上の扱い |
| --- | --- | --- |
| tree traversal | $O(N)$ | 全unitをたどり、leafを収集します |
| キャッシュ済み近傍との相互作用 | $O(Nk)$ | $k \leq \texttt{maxNeighbors}$、最大32です |
| leaf内の近傍補充 | $O(NB)$ | $B$ はleaf内個体数で、通常設定の上限は16です |
| 外部leafの近傍検索 | 配置と検索範囲に依存 | 空間treeで枝刈りし、近傍が大きく不足した個体だけ間引いて実行します |
| 速度・位置・姿勢の更新 | $O(N)$ | 全個体を1回ずつ更新します |
| tree全再構築 | 概ね $O(N \log N)$ | 10 frameごとに実行します |
| physical reorder | $O(N)$ | 30 frameごとにleaf順へ並べ替えます |
| cluster追跡 | 概ね $O(N)$ + 上限付きcluster処理 | small / school clusterの数に上限を設けています |

ここでいう概ね $O(N \log N)$ は、通常の空間分布と現在の各上限を前提に、定期的なtree maintenanceまで含めた全体の性格を示すものです。空間検索の最悪計算量を保証する表現ではありません。

treeは完全rebuildと局所的なsplit / mergeを組み合わせて維持します。完全rebuildを毎frame実行せず、保守処理の集中を避けます。

### データ配置

シミュレーション状態はC++側のSoAに保持します。

```cpp
positions[i]
velocities[i]
orientations[i]
speciesIds[i]
stresses[i]
```

位置・速度・姿勢はread/write bufferを分離し、1 step中は全個体が同じ時点の状態を参照します。step完了後にbufferをswapします。

近傍キャッシュは個体ごとに `maxNeighbors` 分の領域を持ち、有効要素を先頭側へ詰めます。近傍index、age、stable slotをまとめて保持します。

tree更新後は、種族ごとの領域を維持したままleaf順へphysical storageを並べ替えます。空間的に近い個体をメモリ上でも近づけるための処理です。

reorderではstable IDとphysical indexを分離し、次の参照を同じ対応表で更新します。

- SoAの各buffer
- neighbor reference
- predator target
- tree / leaf index
- inspector / debug reference

### 描画

C++側のシミュレーション状態はWebAssembly memoryを通してJavaScriptから参照します。

| 層 | 主な責務 |
| --- | --- |
| C++ | 個体状態、相互作用、空間階層、cluster、運動更新 |
| WebAssembly | C++の状態と処理をブラウザへ公開 |
| JavaScript | WASM buffer view、simulation step、描画データの受け渡し |
| Three.js | InstancedMesh、LOD、camera、post-process |

魚種ごとのモデルを `InstancedMesh` で描画し、距離に応じてLODを切り替えます。イワシのモデルがそろうと泳ぎ始め、ほかの魚は後から読み込みます。水中fog、Bloomなどの描画処理はシミュレーション状態を変更しません。

## 性能と検証

性能変更は、同一条件での計測とシミュレーション状態の検証を分けて評価します。

| 変更 | 確認 |
| --- | --- |
| 挙動を変えない最適化 | fixed seed / fixed dt / 1 taskでchecksum一致 |
| physical reorder | stable ID基準の状態一致、参照index validation |
| 相互作用・時間処理の変更 | native Releaseで挙動差を確認 |
| 性能改善 | 同一条件のA/B benchmark |
| hotspotの特定 | 区間計測、CPU sampling、必要に応じてPMC |
| 描画変更 | Release相当の実画面、Console / WebGL error |
| deploy | production build後に公開URLを確認 |

### Native benchmark

native benchmarkでは、CPU側の処理を区間ごとに計測します。

| 区間 | 内容 |
| --- | --- |
| interaction | 近傍選択と相互作用 |
| kinematics | 速度・位置・姿勢の更新 |
| tree build | 空間階層の再構築 |
| reorder | physical storageの並べ替え |
| cluster update | small / school clusterの更新 |

固定seed、個体数、task数、warmup、measurement frame数を指定できます。挙動同値の最適化では、性能値とは別にsimulation checksumを比較します。

### Browser benchmark

browser benchmarkでは、次の処理を分離して計測します。

- WASM simulation
- JavaScript側のinstance packing
- render submission
- GPU timer query
- 実フレーム間隔

実画面のFPSは最終的な体感指標として使用しますが、CPU simulation、JavaScript、GPUのどこが律速しているかの判断には区間別の計測を使用します。

測定条件とコマンドは [`scripts/bench.md`](scripts/bench.md)、変更ごとの検証基準は [`docs/testing.md`](docs/testing.md) を参照してください。

## パラメータ

UIには、魚種ごとの挙動を決める `SpeciesParams` と、全体へ作用する調整値があります。通常のパラメータ変更は実行中のWASMへ逐次反映され、個体数または捕食者フラグの変更時は群れを再初期化します。設定はブラウザの `localStorage` に保存されます。

### 魚種ごとの主要項目

| 名前 | 役割 |
| --- | --- |
| `cohesion`, `cohesionRange` | 近傍側へ寄る強さと、その参照距離 |
| `separation`, `separationRange` | 近すぎる個体から離れる強さと、作用距離 |
| `alignment`, `alignmentRange` | 近傍の速度方向へ揃える強さと、その参照距離 |
| `maxSpeed` | 平常時の巡航速度の目安。逃避時は `escapeSpeedScale` 倍まで上がる |
| `maxNeighbors` | 近傍として保持する最大数。挙動と探索量の両方に影響する |
| `maxTurnAngle` | 旋回角速度の上限。速さには依存しない |
| `torqueStrength` | 回転トルク。目標の角速度へ近づく速さ。小さいほど旋回が尾を引く |
| `horizontalTorque` | 上下方向の傾きを水平へ戻す強さ |
| `lambda` | 巡航速度へ戻る速さ |
| `tau` | 通常魚が同じ近傍IDを保持する時間。寄与は寿命まで徐々に減衰する |
| `predatorAlertRadius` | 捕食者を検知して逃避を始める距離 |
| `schoolCohesion` | 群れの縁にいる個体が群れの中心へ引かれる強さ。小さいほど移動や分裂が増え、大きいほどまとまる |
| `schoolSize` | 集まりたい仲間の数。周りにこの数が見えると、それ以上は集まろうとしない。小さいほど小さな群れに分かれ、1でほぼ単独になる |
| `wander` | 自分から向きを変え続けるゆらぎの大きさ。整列が強いほど打ち消される |
| `glide` | 尾を振って加速し、惰性で進む緩急の幅。0なら休まず尾を振る |
| `swimRange` | 遊泳域のうち泳ぎ回る広さ。1で全体を使い、小さいほど種全体の重心が中央に留まる |
| `isPredator` | 捕食者として扱うか |

### 全体調整

| 名前 | 役割 |
| --- | --- |
| `threatDecay` | 捕食者から離れた後に脅威状態が減衰する速さ |
| `maxEscapeWeight` | 通常の群泳に対して逃避をどこまで優先するか |
| `baseEscapeStrength` | 捕食者から離れる操舵の強さ |
| `escapeSpeedScale` | 逃避時の速度倍率 |
| `alarmRelay` | 脅威が近傍へ伝わる割合 |
| `startleInterval` | 自発的な驚きの平均間隔（秒）。1匹から周囲の一帯へ数フレームで広がる |
| `softBoundaryStart`, `softBoundaryRadius`, `softBoundarySteer` | 遊泳域の内側・外側の半径と、中心へ戻す強さ |
| `schoolSightRange` | はぐれた個体が仲間を見つけられる距離 |

ワールド座標の1 unitは1 mとして扱います。各値は独立ではなく、近傍数、作用範囲、速度、旋回能力の組み合わせによって群れの密度・形状・回転が変化します。

## プロジェクト構成

| パス | 内容 |
| --- | --- |
| `src/wasm` | 個体更新、空間階層、近傍cache、cluster、WASM binding |
| `src/simulation` | WASM初期化、buffer view、simulation step |
| `src/rendering` | InstancedMesh、LOD、水中表現、post-process |
| `src/components` | 設定UI |
| `src/benchmark` | browser benchmark |
| `scripts` | build、native benchmark、deploy関連 |

責務境界は [`docs/architecture.md`](docs/architecture.md) を参照してください。

## セットアップ

必要環境:

- Node.js / npm
- Emscripten SDK
- CMake

```powershell
npm run serve
```

production build:

```powershell
npm run build
```

GitHub Pagesへの公開には `npm run deploy` を使用します。

利用可能なコマンドは [`docs/command_cheatsheet.md`](docs/command_cheatsheet.md) を参照してください。

## 開発資料

- [`docs/architecture.md`](docs/architecture.md) — 実装の責務境界
- [`docs/steering.md`](docs/steering.md) — Guide / Obstacle steering API
- [`docs/testing.md`](docs/testing.md) — 変更内容ごとの検証方針
- [`docs/engineering/agent_harness.md`](docs/engineering/agent_harness.md) — バグ修正と画面確認
- [`scripts/bench.md`](scripts/bench.md) — benchmarkの条件と計測項目

## 参考文献

- [大規模な魚群シミュレーションのための階層的Boidアルゴリズム](https://ipsj.ixsq.nii.ac.jp/records/37917)
- [Emergence of a Giant Rotating Cluster of Fish in Three Dimensions by Local Interactions](https://doi.org/10.7566/JPSJ.91.064806)

## ライセンス

[MIT License](LICENSE)

イワシ以外の魚のモデルは [なちゃっと水族館](https://cda-social.github.io/aquarium/models-gallery.html)（CC0 1.0）のものを軽くして使っている。

水面の波テクスチャと光の投影は [Abyssal Garden](https://github.com/Noniv/abyssal-garden)（MIT License）を基にしている。全文は [public/licenses/abyssal-garden.txt](public/licenses/abyssal-garden.txt) に同梱している。
