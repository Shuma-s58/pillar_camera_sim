# 実機カメラ + Florence-2 + 初期位置基準の相対移動量推定 (ROS 2)

既存の `pillar_camera_sim` を拡張し、USB/UVC カメラと2本の実物の柱で、初期位置からの前後・左右の移動量を推定します。カメラ内部パラメータの厳密なキャリブレーションは不要です（後述の近似条件を満たす場合）。既存のシミュレーション用ノードとlaunchは維持しています。実機とシミュレーションは同じ相対推定ノードを使用します。

## 1. 使用する環境

- Ubuntu / ROS 2 Humble など、`colcon`、Python 3
- USB/UVC カメラ（Linux V4L2対応）、固定された2本の柱、必要に応じてメジャー
- `florence2_work` の `florence2_phrase.py` と専用の Python 仮想環境（既存の設定を流用）
- RViz2（表示が不要なら省略可能）

ROS 2のPythonとFlorence-2の仮想環境は分離します。Florence-2のインストールは https://github.com/Shuma-s58/florence2_work のREADMEを参照してください。

## 2. 配置・ビルド

全体版ZIPの場合は、中の `pillar_camera_sim/` を `~/ros2_ws/src/` に配置します。すでにリポジトリがある場合は差分ZIPを解凍し、その内容をリポジトリのルート（`package.xml` があるフォルダ）に追加・上書きします。既存の編集がある場合はバックアップし、`git diff` で確認してください。

```bash
source /opt/ros/humble/setup.bash  # Humbleの例。使用中のROS 2に変更
sudo apt update
sudo apt install python3-opencv python3-numpy python3-colcon-common-extensions \
  ros-${ROS_DISTRO}-std-srvs ros-${ROS_DISTRO}-rviz2
cd ~/ros2_ws
rosdep install --from-paths src/pillar_camera_sim --ignore-src -r -y
colcon build --symlink-install --packages-select pillar_camera_sim
source install/setup.bash
```

`config/florence2.yaml` の `python` と `script` は既存設定の `~/florence2_work/.venv/bin/python`、`~/florence2_work/florence2_phrase.py` です。実際のパスに合わせて修正してください。`prompt` は既定で `A white vertical pillar.` です。実物の柱の色や形状に合わせて変更できます。

## 3. 実験準備

1. 2本の柱を同一の奥行きに固定します。カメラの正面方向と柱を結ぶ線が直交するようにします。
2. 初期距離 `Z0` をカメラから柱中心を通る平面まで測ります（メートル単位の前後移動が必要な場合だけ）。柱の中心間隔 `B` を実測します（メートル単位の左右移動が必要な場合だけ）。
3. カメラを初期位置に固定し、2本の柱が見えるようにします。カメラの向き、ズーム、フォーカス、解像度は途中で変更しないでください。可能ならオートフォーカスも固定します。
4. カメラのデバイスを確認します。

```bash
ls /dev/video*
# sudo apt install v4l-utils  # 必要な場合
v4l2-ctl --list-devices
```

カメラの設定は `config/real_camera.yaml` です。解像度・FPSはカメラに依存し、指定と異なる場合があります。`fx` と `fy` は未校正を表す `0.0` が既定値です。相対推定では利用しません。

## 4. 実機モードの起動

初期距離を3.0 m、柱の中心間隔を0.66 mと実測した場合の例です。実際の値に変更してください。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch pillar_camera_sim real_camera.launch.py \
  camera_device:=/dev/video0 initial_distance_m:=3.0 pillar_spacing_m:=0.66
```

初期距離を測らずに実験する場合は `initial_distance_m:=0.0`（既定）を使います。`forward_m` と `current_range_m` は `null` になり、`approach_ratio` で接近割合を確認します。柱間隔も不明なら `pillar_spacing_m:=0.0` を使います。左右の `right_m` は `null` になり、`right_ratio` を確認できます。

GUIなしで動かす場合は `use_rviz:=false` を追加します。基準位置を手動で確定したい場合は `auto_reference:=false` を追加し、後述のサービスを呼び出してください。

**初回の有効な検出結果（`reason: reference_saved`）が出るまでは、カメラを移動しないでください。** Florence-2は撮影後に外部プロセスで推論するため、表示には時間差があります。カメラを停止してから、その位置で撮影された結果を確認します。

## 5. 推定値を確認する

別の端末で実行します。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 topic echo /camera/relative_estimate
```

JSON出力の主要フィールドの例（実際には `std_msgs/msg/String` の `data` 内にJSONが入ります）。

```json
{
  "valid": true,
  "reference_initialized": true,
  "reference_pending": false,
  "reason": "ok",
  "initial_distance_m": 3.0,
  "pillar_spacing_m": 0.66,
  "reference_separation_px": 154.0,
  "reference_offset_px": 0.0,
  "current_separation_px": 231.0,
  "current_offset_px": -35.0,
  "range_ratio": 0.6666666667,
  "approach_ratio": 0.3333333333,
  "right_ratio": 0.1515151515,
  "forward_m": 1.0,
  "right_m": 0.1,
  "current_range_m": 2.0
}
```

| フィールド | 意味 |
|---|---|
| `valid` | 2本の柱と基準が有効で、計算できたか。実物の柱の同一性や幾何学条件を保証するものではない |
| `reference_initialized` | 基準保存済みか |
| `reference_pending` | 次の有効画像で基準を保存する状態か |
| `reason` | `reference_saved`、`ok`、無効時の理由など |
| `forward_m` | 初期位置からの前後移動量。正は前進、負は後退。初期距離が不明なら `null` |
| `right_m` | 初期位置からの左右移動量。正はカメラが右に移動、負は左。柱間隔が不明なら `null` |
| `current_range_m` | 現在の推定奥行き距離。初期距離が不明なら `null` |
| `range_ratio` | 現在距離 / 初期距離。初期位置で1 |
| `approach_ratio` | 初期距離に対する前進割合。0.2は初期距離の20%前進 |
| `right_ratio` | カメラの右方向移動量 / 実際の柱中心間隔 |
| `reference_separation_px` / `current_separation_px` | 初期 / 現在の柱中心間隔（px） |
| `reference_offset_px` / `current_offset_px` | 初期 / 現在の柱中点と画像中心の差（右が正、px） |
| `stamp_sec`, `stamp_nanosec` | 元画像の撮影時刻（推論の完了時刻ではない） |
| `reference_stamp_sec`, `reference_stamp_nanosec` | 基準画像の撮影時刻 |

`valid=false` のときは相対移動量・割合が `null` になります。基準画像自体は保持します（リセットしない限り）。初期距離を指定しなくても、割合を計算できれば `valid=true` になります。

## 6. 初期位置を再設定する

カメラを停止して、現在の位置を新たな基準にする場合は次を実行します。サービスの `success=true` は再登録要求の受付を表します。新しい基準が保存されるのは、その要求後に撮影した有効な2本柱の画像を処理した時点です。

```bash
# 新しい初期位置からの実測距離（必要な場合）を設定。
# 不明なら必ず 0.0 にする。以前の初期距離をそのまま使わない。
ros2 param set /relative_estimator initial_distance_m 2.5
ros2 service call /camera/reset_reference std_srvs/srv/Trigger "{}"
```

`reference_saved` と `forward_m=0.0` / `right_m=0.0`（スケールが既知の場合）を確認してから移動してください。柱間隔を変更した場合も `ros2 param set /relative_estimator pillar_spacing_m 実測値` と基準リセットが必要です。メートル換算に使う2つの値は基準保存時に固定します。ノード再起動で基準は消えます。

## 7. シミュレーションでの確認

実機モードを停止してから、次のlaunchを実行します。

```bash
ros2 launch pillar_camera_sim relative_simulation.launch.py \
  initial_distance_m:=3.0 pillar_spacing_m:=0.66
```

基準が保存されたことを確認してから、別端末でキーボード操作を起動します。

```bash
ros2 run pillar_camera_sim keyboard_teleop
```

`W/S` で前進・後退、`A/D` で左右移動。既定の移動刻みは0.10 mです。前後・左右の平行移動のみで評価してください。`Q/E` の旋回や `R/F` の上下移動は本推定の対象外です。初期距離は既定の仮想配置（柱X=3.0 m、カメラX=0.0 m）に対応します。シミュレーション設定を変えた場合は `initial_distance_m` も合わせます。柱間隔はlaunch引数で仮想柱と検出・相対ノードに共通設定されます。

既存の `simulation.launch.py` と `florence2_simulation.launch.py` は従来通り動作する構成です。シミュレーションと実機は同じトピック名なので、同時に起動しないでください。

## 8. 処理と計算式

```
実機 real_camera_node / 仮想 simulation_node
    ↓ /camera/image_raw
florence2_detector
    ↓ /florence2/detections (2本のbbox、画像サイズ、撮影時刻)
relative_estimator
    ↓ /camera/relative_estimate (JSON String)
```

初期・現在画像の左右の柱の中心間隔を `d0, d1`、2本の中点と画像中心とのずれを `e0, e1` とします。

```
range_ratio = d0 / d1
approach_ratio = 1 - d0 / d1
forward_m = Z0 * approach_ratio
current_range_m = Z0 * range_ratio
right_ratio = e0 / d0 - e1 / d1
right_m = B * right_ratio
```

焦点距離は比をとることで消去されます。ただし左右推定では画像中心を光学中心と近似しています。レンズ歪みの補正・回転推定・3次元姿勢推定は行いません。

## 9. トピックとデバッグ

| トピック | 内容 |
|---|---|
| `/camera/image_raw` | カメラ画像（bgr8） |
| `/camera/camera_info` | カメラ内部パラメータ（未校正時はK/P/Rが0） |
| `/florence2/image_annotated` | 検出矩形を描画した画像 |
| `/florence2/detections` | 柱候補と画像サイズ・撮影時刻 |
| `/florence2/estimate` | 従来の絶対推定。未校正の実機では `valid=false`、相対推定には使用しない |
| `/camera/relative_estimate` | 今回の相対位置推定 |
| `/camera/reset_reference` | 基準再設定サービス（`std_srvs/srv/Trigger`） |

```bash
ros2 node list
ros2 topic hz /camera/image_raw
ros2 topic echo /florence2/detections
ros2 topic echo /camera/relative_estimate
```

`max_detection_age_sec` は元画像の撮影から許容する最大時間（既定60秒）です。推論に時間がかかる環境では設定を調整できますが、過去の位置を示す可能性があるので、カメラを停止して検証します。検出の途絶時はウォッチドッグで `valid=false` になります。`min_separation_px` は既定10 pxです。1本のみ、重複したbbox、水平端で切れた柱、画像サイズ変更などは無効にします。

実機のカメラが開かない場合は `/dev/video*`、デバイスアクセス権限や他アプリによる占有を確認してください。USB/UVC以外では適切なROS 2ドライバを利用する必要があります。その際、既存検出ノードは `rgb8` または `bgr8` と Reliable QoS の画像を購読するため、ドライバとトピック名・QoSを合わせてください。

## 10. 検証・制約

- 実際の柱が固定され、同じ奥行きにあることが前提です。カメラが旋回・傾斜すると、前後移動と回転による見え方の変化を区別できません。
- 画像中心を光学中心として近似し、歪みは補正していません。広角レンズや画像端では誤差が増えます。
- 初期距離を実測しない場合は、前後のメートル単位は求められません。柱間隔を実測しない場合は、左右のメートル単位は求められません。
- Florence-2は既存方式（推論ごとに外部プロセスを起動）を維持しているので、リアルタイム制御向けの速度は保証しません。誤検出やbboxの揺れもあります。RViz2の画像で正しい2本か確認してください。
- 実機の自動走行・モータ制御は実装していません。自動制御に用いる場合は時刻、品質、停止処理を別途設計してください。
- Pythonの相対幾何計算の単体テスト、既存幾何計算のテスト、Python構文・設定ファイルの静的確認は可能です。ROS 2、実機カメラ、Florence-2モデルを動かす実環境での統合検証は未実施です。

```bash
cd ~/ros2_ws/src/pillar_camera_sim
python3 -m pytest -q test
```

最初は10 cmずつ平行移動し、メジャーによる実測値と `forward_m`、`right_m` を比較してください。
