# nextage_tutorials

## jsk-nextage tutorials

### Setup

```bash
cd ~
mkdir -p colcon_ws/src
cd colcon_ws/src
git clone https://github.com/Michi-Tsubaki/rtmros_tutorials.git -b ros2
sudo apt update
sudo apt upgrade
rosdep update
rosdep install --from-path src -iry --skip-keys "realsense2_camera realsense2_description"
colcon build --packages-up-to nextage_tutorials --symlink-install
```


### Launch

#### Terminal 1 (`ros1_bridge`)

接続先ホストを `NEXTAGE_HOST` として Terminal の環境変数に設定してから起動してください．

```bash
source ~/colcon_ws/install/setup.bash
colcon_cd nextage_tutorials # colcon_cdが使える場合
cd launch
./bridge.sh
```

#### Terminal 2 (cameras and force torque sensors)

```bash
source ~/colcon_ws/install/setup.bash
ros2 launch nextage_tutorials nextage.launch.xml 
```

### JointStateの配信

ブリッジ由来の `/joint_states` はNEXTAGE本体の状態として維持します。
`nextage.launch.xml` の補助グリッパーノードは、本体の受信メッセージに
`lhand_joint` / `rhand_joint` の既定位置を補い、`/display_joint_states` に配信します。
`robot_state_publisher` はこの統合済みトピックを使用します。元のタイムスタンプと
既存の関節値は保持し、本体データが来ない間は配信しません。
これにより、グリッパーだけのメッセージが `/joint_states` に混在しなくなります。
`publish_gripper_joint_states:=false` の場合は従来どおり本体の `/joint_states` を直接使用します。

`gripper_joint_state_publisher.py` 単独起動時は従来の周期配信が既定です。
統合モードでは `source_topic` と異なる `output_topic` を指定してください。
このモードの配信周期は本体の受信周期に従い、`publish_rate` は単独配信時だけ使用します。

### カメラ構成

`nextage.launch.xml` のカメラ設定は以下のとおりとなっています．

| 位置 | 機種 | カラー配信の設定fps | カラー画像トピック |
| --- | --- | ---: | --- |
| 上部 | L515（シリアル `f0233276`） | 30 | `/top_camera/color/image_raw` |
| 作業用 | L515（シリアル `f0265585`） | 30 | `/task_camera/image_raw` |
| 右手 | Innomaker（ポート `5.1.1`） | 15 | `/rhand_camera/color/image_raw` |


### Nextage Openでの Admittance control (Impedance Control, 力補償付きの位置制御) の使い方

まず，腕に関節角を送るノードは一旦すべて停止してください．
次に，各端末で， `source ~/colcon_ws/install/setup.bash` を実行し，`nextage_tutorials/launch` ディレクトリで以下のコマンドを実行してください．

#### 起動

**Terminal 1**

```bash
ros2 launch nextage_tutorials ft_compensation.launch.xml
```

**Terminal 2**

```bash
ros2 launch nextage_tutorials admittance_bringup.launch.xml
```

**Terminal 3**

腕が静止してから，左右のコントローラを有効にしてください．

```bash
ros2 control switch_controllers -c /admittance/controller_manager  --activate larm_admittance_controller rarm_admittance_controller --strict
```

#### Admittance control の調整

[config/nextage_admittance.yaml](config/nextage_admittance.yaml) を編集し，再ビルドしてから Terminal 2 を再起動します．
`params_file:=...` で別の YAML を指定する場合も，`/**/admittance_transport` の停止閾値を両方とも正の有限な浮動小数点数で指定してください．

| 設定先 | パラメータ | 意味 |
| --- | --- | --- |
| admittance_transport（左右共通） | force_stop_limit_n | 補償後の各軸の力の停止閾値（N） |
| admittance_transport（左右共通） | torque_stop_limit_nm | 補償後の手首センサ各軸のトルクの停止閾値（N·m） |
| 左右各コントローラ | admittance.mass | 仮想質量・慣性 |
| 左右各コントローラ | admittance.damping_ratio | 減衰比（1.0 で臨界減衰） |
| 左右各コントローラ | admittance.stiffness | ばね定数（並進 N/m，回転 N·m/rad） |
| 左右各コントローラ | admittance.joint_damping | 関節速度に対する減衰係数 |
| 左右各コントローラ | ft_sensor.filter_coefficient | 力覚入力のフィルタ係数 |

配列は x, y, z, rx, ry, rz の順です．起動引数 `axes` で並進軸を選択します（既定は x,y,z）．
回転を制御しない場合も，力・トルクのいずれかの軸の絶対値が閾値を超えると保護停止します．
校正時の閾値は別設定です．

#### 保護停止から復帰するには

手先から力を抜いて腕が静止したら，以下のコマンドで停止を解除できます．

```bash
ros2 service call /admittance/reset_fault std_srvs/srv/Trigger '{}'
```

`success: true` が返ったら，Terminal 3 の有効化コマンドを再実行します．


#### 力覚センサのキャリブレーション

初めて使うときや工具の交換などで再校正が必要なときは，力覚補償と admittance controller を止めて，片腕ずつキャリブレーションをします．

```bash
ros2 launch nextage_tutorials ft_calibration.launch.xml arm:=larm  install_file:="$HOME/.ros/nextage/larm_ft_payload.yaml"
```

右腕は `arm:=rarm` と `rarm_ft_payload.yaml` を指定してください．
合格したら `Ctrl+C` で校正を終了します．
