# rabbits_description

[![CI](https://github.com/rabbits-robotics/rabbits_description/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_description/actions/workflows/ci.yml)

機体の URDF（xacro）と、rviz での表示 launch。

## 構成

| 置き場 | 内容 |
|---|---|
| `urdf/機体名/` / `meshes/機体名/` | 機体ごとの URDF とメッシュ。`proto1`（オムニ 4 輪 + 砲塔 Yaw / Pitch）、`gamma`（脚 4 本 + 首 Yaw / Pitch + カメラ） |
| `urdf/common/` | 機体をまたいで使うもの（色の定義）。xacro の引数 `tint:="R G B"`（0〜1 を 3 つ）を付けると、全リンクをその 1 色で描く |
| `config/gamma_linkage.yaml` | gamma の脚リンクと首の寸法。xacro とノードが読む |
| `linkage_state_publisher` | gamma の脚の派生関節を計算して足すノード（ミキサー） |
| ライブラリ `rabbits_description::rabbits_description` | `gamma_linkage.yaml` の読み込みと、4 輪の接地点から胴体の置き方を求める計算。rabbits_sim と rabbits_gui も使う |
| `launch/display.launch.py` | rviz での表示 |
| `docs/` | 脚リンクの記号、首の寸法、メッシュの原点の図 |

## インターフェース

### linkage_state_publisher

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 入力 | `motor_joint_states` | `sensor_msgs/JointState` | モータの関節角（bridge の `joint_states` をリマップしたもの） |
| 出力 | `joint_states` | `sensor_msgs/JointState` | 入力に、脚の派生関節を足したもの |
| TF | `base_footprint → base_link` | | 4 輪の接地点が地面に乗る胴体の置き方 |

| パラメータ | 既定 | 内容 |
|---|---|---|
| `linkage.*` | （必須） | 脚リンクの寸法。`config/gamma_linkage.yaml` を渡す |
| `publish_footprint` | `true` | `base_footprint → base_link` の TF を出す |
| `fill_zero_joints` | 首の関節 | 入力に無いとき 0 で埋めて出す関節 |

## 使い方

```bash
ros2 launch rabbits_description display.launch.py robot:=gamma use_gui:=true   # スライダで関節を動かして確認
ros2 launch rabbits_description display.launch.py robot:=gamma                # joint_states は外から
```

ライブラリを使う側は、`package.xml` に `<depend>rabbits_description</depend>`、CMake で `find_package(rabbits_description REQUIRED)` と `target_link_libraries(x rabbits_description::rabbits_description)`。

## ビルド・テスト

```bash
colcon build --packages-up-to rabbits_description
colcon test --packages-select rabbits_description
colcon test-result --verbose
```

## 運用上の注意

- `config/gamma_linkage.yaml` は、gamma のファームウェアが持つ同じ寸法と対で更新する
- 関節名は、rabbits_bridge の `config/gamma.yaml` の `joints` と同じにする
- ミキサーが落ちると、`robot_state_publisher` に何も届かなくなる。`joint_states` を出すのはミキサーだけにしているため

### CAD からメッシュを書き出すとき（gamma）

STL はリンクごとに 1 ファイル（バイナリ、mm）で、`meshes/gamma/` に置く。各 STL の原点と軸は、そのリンクの URDF フレームに一致させる。xacro 側の visual origin を 0 のままにするため。

- 右手系、ゼロ姿勢（脚はモータ原点 = 最下点、首はまっすぐ前）で書き出す
- 同じ形の脚と車輪は、右前の 1 組だけ書き出して 4 本に使い回す
- 脚の部品の原点は、横方向を部品の厚みの中央ではなく脚の中心面（車輪の中心を通り、クランクとバーが動く面）に取る
- 1 ファイルは 1〜2 MB 以下にする。大きすぎるときは三角形を減らす

| STL | 中身 | 原点 | 軸 |
|---|---|---|---|
| `base` | 胴体と、胴体に固定の部品 | CAD の原点（ベースプレートの底面と Yaw 軸の交点） | x 前、y 左、z 上 |
| `crank` | 右前のクランク | 脚モータ軸 | z = モータの回転軸、x = 先端ピンの向き |
| `coupler` | 右前の連結リンク | クランク先端ピン | z = ピンの軸、x = ホルダ上端ピンの向き |
| `bar` | 右前のバー | 胴体側ピン | z = ピンの軸、x = ホルダ側ピンの向き |
| `holder` | 右前の車輪ホルダ | 上のバーのホルダ側ピン | z = ピンの軸、x = 水平で外向き |
| `wheel` | 右前の車輪 | 車輪の中心 | z = 回転軸で外向きが正、x = 上 |
| `neck_yaw` | Yaw 軸で回る部品 | Yaw 原点 | x 前、y 左、z 上 |
| `neck_pitch` | Pitch 軸で回る部品すべて | Pitch 軸上で Yaw 軸の真上の点 | z = ピッチ軸（左向き）、x 前、y 下。カメラ水平で書き出す |

図は [docs/gamma_mesh_origins.svg](docs/gamma_mesh_origins.svg)。

## 設計方針

- URDF とメッシュは機体ごとに分け、機体をまたいで使うものだけ `urdf/common/` に置く
- 符号は REP-103。リンクのフレームは「z = その関節の回転軸、x = ゼロ姿勢でのリンクの長さ方向」にし、メッシュの座標系と同じにする。関節の値はゼロ姿勢からの変化分で、正が車体の上がる向き
- gamma の base 原点は CAD の原点にする。CAD の座標をそのまま使うため
- gamma の脚は 4 節リンクで、URDF は木構造なのでループを連結リンクの先端で切る。切った先の関節はモータ角の線形な関数ではなく、`mimic` で表せないので、ミキサーが計算して `joint_states` に足す。記号は [docs/gamma_leg_linkage.svg](docs/gamma_leg_linkage.svg)
- `joint_states` を出すのはミキサーだけにする（1 トピック 1 発行元）
- ミキサーは、入力に無い首関節を 0 で埋める。首のモータが未接続でも、カメラと IMU までの TF がつながるようにするため
- `imu_link` の向きは `camera_link` と同じにし、回転を持たせない。IMU の軸の入れ替えはファームウェアが済ませるので、TF で二重に回さない
- `roll_joint` は寸法 0 の論理関節として残す。上位コントローラとファームウェアで関節の並びを変えないため
- 寸法の読み込みと接地点の計算はライブラリにまとめ、ミキサー、偽ファーム、表示のノードで同じものを使う

寸法の図は [docs/gamma_neck_dims.svg](docs/gamma_neck_dims.svg)。

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
