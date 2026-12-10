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

接続先ホストを `NEXTAGE_HOST` として端末の環境に設定してから起動してください。新規 SSH トンネルを開く場合、`nextage_raw.launch.xml` もこの変数を参照します。SSH 接続先を個別に指定するには `ssh_target` を使用します。

```bash
cd ~/colcon_ws/src/rtm_tutorials/nextage_tutorials/launch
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

`nextage.launch.xml` のカメラ設定は以下のとおりです。

| 位置 | 機種 | カラー配信の設定fps | カラー画像トピック |
| --- | --- | ---: | --- |
| 上部 | L515（シリアル `f0233276`） | 30 | `/top_camera/color/image_raw` |
| 作業用 | L515（シリアル `f0265585`） | 30 | `/task_camera/image_raw` |
| 右手 | Innomaker（ポート `5.1.1`） | 15 | `/rhand_camera/color/image_raw` |

上部と作業用のL515はUSB 3接続で、カラー1280×720・30 fps、深度1024×768・30 fpsを使用します。
カラーの設定fpsは上部が `l515_fps`、作業用が `task_l515_fps` です。解像度を含む設定はそれぞれ `top_l515_color_profile` と `task_l515_color_profile` で指定できます。
深度プロファイルは上部が `top_l515_depth_profile`（既定の設定fpsは `l515_depth_fps`）、作業用が `task_l515_depth_profile` です。
作業用の色付き点群は `/task_camera/depth/color/points` に配信します。
作業用L515のシリアルは `task_l515_serial_no` で指定できます。
右手のUSBカメラの640×480 MJPEGは撮影30 fps、ROS配信15 fpsです。配信fpsは `camera_fps` または `usb_camera_fps` で指定できます。
右手のUSBカメラは `/dev/v4l/by-path/` で指定します。配線を替える場合は `rhand_video_device` に対応するポートを指定してください。
上部、作業用、右手のカメラはそれぞれ `launch_top_camera:=false`、`launch_task_l515:=false`、`launch_rhand_camera:=false` で無効化できます。
既存のlaunchを停止してから再起動すると変更が反映されます。

### 実機での力覚センサの自動キャリブレーション

`ft_payload_calibration.launch.xml` は **実機を動かします**。既存の
`nextage.launch.xml` とROS 1ブリッジを起動し、手先を無接触・無負荷にして、
手首の周囲に動作空間を確保してください。他の操作ノードからの指令は止めます。
関節リミットは確認しますが、衝突回避プランニングは行いません。

```bash
cd ~/colcon_ws
colcon build --packages-select nextage_tutorials --symlink-install
source install/setup.bash
# 右腕。左腕は arm:=larm（同時に起動しない）
ros2 launch nextage_tutorials ft_payload_calibration.launch.xml arm:=rarm
```

処理は2つのスクリプトに分かれています。

- `scripts/ft_calibration_motion.py`: `/fullbody_controller/follow_joint_trajectory_action`
  に全15関節の目標を送り、選択腕の手首2軸だけを変えます。腰・頭部と反対腕の
  関節角は開始時の値に保持します。
  各移動の成功と2秒間の静止を確認してから、同定ノードに収集を依頼します。
- `scripts/ft_payload_identification.py`: 各姿勢で200サンプルを収集します。
  センサ時刻のTFからセンサ座標系の重力を求め、全姿勢を使って
  `F = m*g + b_force`, `T = (m*r) × g + b_torque` を最小二乗で解きます。
  力・トルクのバイアス6成分、質量、センサ原点からの重心位置を同定します。

既定の9姿勢は `config/ft_calibration_poses.yaml` の開始姿勢からの相対角度です。
手首2軸は最大±0.35 rad動かし、腰は動かしません。1移動は最低5秒です。
全部の計測が終わると開始姿勢に戻ってから同定します。途中で失敗した場合は
後続の移動を送らず、実行中のactionのキャンセルを要求します。失敗時に
自動で開始姿勢へ戻る動作は行いません。

正常終了後は次のファイルが保存されます。既存の同名ファイルは置換されます。

- `~/.ros/nextage/rarm_ft_payload.yaml`: 質量[kg]、重心[m]、バイアス[N, Nm]、
  推定残差、姿勢ごとの測定値。左腕では `larm_...`。
- `~/.ros/nextage/rarm_ft_payload.admittance.yaml`: admittance_controller用の
  `gravity_compensation.CoG.pos` と `CoG.force`（質量×9.80665 [N]）。

同定ノードは正常終了後も動作し、右腕なら
`/right_ft/force_torque_compensated` に重力・バイアス補償済みの値を出します。
Ctrl-Cで終了できます。姿勢の多様性不足、静止時のばらつき、モデル残差過大、
非正の質量はエラーになります。負の質量の場合はセンサの符号・座標系を確認します。
センサが反力側の符号を出していることを確認できた場合にのみ `wrench_sign:=-1.0`
を指定します。姿勢や閾値はlaunch引数と設定ファイルで変更できます。

### Admittance controllerへの接続

`admittance.launch.xml` は既存のROS 2 controller_managerに検出した腕のコントローラを
登録します。既定ではinactiveです。現在のhrpsysのROS 1→ROS 2 actionブリッジだけでは
実行できません。`admittance_controller` と `kinematics_interface_kdl` に加えて、
関節のposition command/stateと力覚6成分のstate interfacesを公開する
ros2_control hardware adapterが必要です。`config/nextage_admittance.yaml` の
FT名も、そのadapterが公開する名前に合わせてください。

```bash
ros2 launch nextage_tutorials admittance.launch.xml
# hardware adapterがバイアスのみ補正した値を提供する場合（検出される全腕の設定を含める）:
ros2 launch nextage_tutorials admittance.launch.xml \
  gravity_params_file:=/path/to/combined_payload.admittance.yaml
```

生成されたadmittance用重力設定は、hardware adapter側でセンサの符号と
バイアスを補正し、**重力成分は残した値**に適用します。補償済みトピックをadapterの
入力に使う場合は、コントローラ側の `CoG.force` を0.0にして二重補償を避けます。
`wrench_reference` は目標の力オフセットであり、測定値の入力先ではありません。
このlaunch群はhardware adapterの代替にはなりません。

1姿勢だけのゼロ点調整には `ft_zero_calibration.launch.xml` もありますが、
姿勢が変わる用途では上記の複数姿勢キャリブレーションを使います。
キャリブレーション中にadmittance制御を同時に有効にしないでください。

### hrpsysトピック経由の接続

`admittance_bringup.launch.xml` は既存の `topic_based_hardware_interfaces` を使います。
関節には `joint_state_topic_hardware_interface/JointStateTopicSystem`、
力センサには `cm_topic_hardware_component/CMTopicSystem` を使用し、独自hardware pluginはありません。

通信経路は hrpsys ↔ ROS 1 ↔ ROS 2 ↔ メッセージ変換 ↔ 既存hardware interfaces ↔ admittance controller です。
`scripts/admittance_topic_adapter.py` は以下の形式変換と送信時の制限だけを担当します。

- `/joint_states` → positionのみの `/admittance/joint_states`。
- `/admittance/joint_commands` (`JointState`) → `/fullbody_controller/command` (`JointTrajectory`)。
- 補償済み `WrenchStamped` → `CMTopicSystem` が受け取る `pal_statistics_msgs`。
  `state_interface.left_ft_sensor/force.x` 等の名前で6成分を対応付けます。

CMTopicSystemの仕様は [上流ドキュメント](https://github.com/ros-controls/topic_based_hardware_interfaces/blob/main/doc/index.rst) を参照してください。
ROS 2側の `/joint_states` と `/fullbody_controller/command` を既存のROS 1ブリッジに接続します。
元の `admittance.launch.xml` は既存managerへの登録用として残しています。
このアダプタは小変位試験用です。50 Hzで制御計算し、軌道送信は最大25 Hz、
目標時間は100 msです。通信を介した制御なのでハードリアルタイムではありません。

#### センサを自動検出して起動

前提：ROS 1ブリッジ・力センサ起動済み、見えている両腕の校正済み。
各ターミナルで `source ~/colcon_ws/install/setup.bash` を実行してください。
Touch teleopと他の腕指令ノードは停止してください。

```bash
# ターミナル1：保存済みの重力・バイアス補償
ros2 launch nextage_tutorials ft_compensation.launch.xml
# ターミナル2：検出した腕のadmittance制御（デフォルトはinactive）
ros2 launch nextage_tutorials admittance_bringup.launch.xml
# 起動時から有効にする場合
ros2 launch nextage_tutorials admittance_bringup.launch.xml inactive:=false
```

`arm` 引数はありません。起動時に5秒間、生の力センサトピックを観測し、
新しいデータを受信できる腕を選びます。左右ともあれば両腕、片方だけなら片腕、
どちらもなければ起動エラーです。後から接続したセンサの追加は再起動が必要です。
補償済みデータが出ない腕を黙って除外せず、校正や補償のエラーとして扱います。
補償ファイルは `~/.ros/nextage/{larm,rarm}_ft_payload.yaml` です。
既に補償トピックの送信元がある腕については補償ノードを追加しません。

両腕の場合も1つの変換ノードが左右の目標をまとめて全身指令を送ります。
コントローラのactivity通知を使い、activeな腕の指令だけを送ります。
`urdf/nextage_admittance.urdf.xacro` が既存URDFにros2_controlの関節・センサ定義を追加します。
腕の選択は起動時のみです。運転中のセンサ切断時は既存の鮮度チェックで停止します。

模擬センサを使った検出・両腕/片腕起動・指令統合・通信断停止の検証：

```bash
ROS_DOMAIN_ID=177 ROS_LOCALHOST_ONLY=1 python3 test/check_admittance_auto.py
ROS_DOMAIN_ID=177 ROS_LOCALHOST_ONLY=1 python3 test/check_admittance_adapter.py
```

```bash
# 両腕の制御を停止（片腕だけの場合はそのコントローラ名だけを指定）
ros2 control switch_controllers -c /admittance/controller_manager --deactivate larm_admittance_controller rarm_admittance_controller --strict
```

#### 再校正が必要な場合

補償ノードとbringupを終了してから実行します（右手は `arm:=rarm`）。
完了後に校正launchをCtrl-Cで終了し、上記の手順で起動します。

```bash
ros2 launch nextage_tutorials ft_payload_calibration.launch.xml arm:=larm wrench_sign:=-1.0
```

現在の取り付けでは両センサとも `wrench_sign:=-1.0` で重力との関係を確認しました。
取り付け・工具・配線を変えた場合は再確認・再校正してください。
保存先は `~/.ros/nextage/{larm,rarm}_ft_payload.yaml` です。
今回の実測値は `config/ft_calibration/2026-11-06/` にも保存しています。
同じ取り付け・工具構成で保存値を直接使う場合は、補償launchに
`calibration_file:=$(ros2 pkg prefix --share nextage_tutorials)/config/ft_calibration/2026-11-06/larm_ft_payload.yaml`
を追加します（右手はファイル名の `larm` を `rarm` に変更）。
補償ノードは保存された座標系・質量・符号・有限値を検証して読み込み、
`/{left,right}_ft/force_torque_compensated` に出力します。
重力はこの段階で除去するため、bringup側のCoG.forceは0に固定しています。
同定に失敗した場合も `.samples.yaml` に測定データを残します。

既定では**センサ座標Xの並進1軸のみ**を有効にします。ハードウェアアダプタは
起動時の関節角から±0.10 rad、指令速度0.10 rad/s、実測からの目標先行0.01 radを上限とし、
関節リミット、腰の移動、過大な力（各軸15 N / 1.5 Nm）、250 msを超えるデータ断、
別のfullbody指令publisherを検出すると停止します。停止後はbringupを再起動してください。
停止時に既に受理された最後の100 ms軌道は実行され得ます。
別経路のaction指令やROS 1側の操作との排他は保証しないので、他の操作を同時に行わないでください。
外部障害物の衝突回避は行いません。

力覚ドライバには再接続時のDTR設定、シリアルの排他open、2秒測定断での終了を追加しています。
既存のrespawn設定により、USB復帰後に再接続します。別launchで同じセンサを重複起動しないでください。

以下は旧TopicSystem構成での実機検証記録です。既存プラグインへの移行後は模擬入力で検証し、実機では未検証です。
実機では左右それぞれ9姿勢から同定し、推定質量は左0.2567 kg、右0.2321 kgでした。
センサXの目標力オフセット0.5 Nで、左約2.62 mm・右約2.46 mmの手先変位と
ゼロ指令への復帰を確認しました。試験後はinactiveです。
無接触時の補償後平均力は各成分約0.21 N以下ですが、微小力を精密に扱う用途では
残差・温度ドリフト・工具の変化をさらに評価してください。

検証:

```bash
python3 -m unittest discover -s test -p test_ft_payload.py
# 現行構成の検証は上記 check_admittance_auto.py / check_admittance_adapter.py を使用。
```
