9.3 骨格検出を使ってみよう
=====

## 概要
ここでは，Raspberry Piに接続したカメラの映像から人の姿勢を推定するプログラムの起動方法と，結果の確認方法を説明します．姿勢推定には，[Raspberry Pi AI HAT+用のYOLOv8m-poseモデル](https://github.com/hailo-ai/hailo_model_zoo/blob/master/docs/public_models/HAILO8/HAILO8_pose_estimation.rst)を使用しています．

このプログラムは，[robot_project_ai](https://github.com/horilaboratory/robot_project_ai)で公開されており，Raspberry Pi 5のAI HAT+を使って推定結果をROS 2のTopicとして配信します．

## 骨格検出プログラムの起動と結果の確認

### RaspberryPiへの接続
まずは，[9.1 準備](/tutorials/tutorial9.1.md)に説明されているとおり，RaspberryPiを接続し，電源を入れてください．電源投入後，起動が完了するまで待ちます（2分ほど待てば起動しているはずです）．なお，**既にRaspberryPiに接続している場合はこの部分の作業は不要**です．

次に，RaspberryPi上で物体認識プログラムを起動するためにRaspberryPi環境にログインします．ログインはUbuntuの端末を開き，以下のSSHコマンドを入力します．

> [!IMPORTANT]
> 接続先のRaspberryPiにあわせてホスト名（接続コマンドの `rpai01.local` の部分）を変更してください．
> 自分が使用しているRaspberryPiの番号に応じて `rpai01.local` 〜 `rpai05.local` のいずれかに変更してください．

```bash
ssh tamagawa@rpai01.local
```

パスワードを聞かれるので，ログインパスワードを入力してください．ログインが完了すると，ターミナルのプロンプト（左側に書いてある文字）が以下のように， `tamagawa@rpai0X:~ $` (Xは利用中のRaspberry Piの番号)に変わります．**この状態で入力されたコマンドは全てRaspberry Pi上で実行されます．**

<img src="/imgs/ai-raspberrypi-login.png" width=80%>

### 姿勢推定プログラムの実行

次に，姿勢推定プログラムを起動します．起動するためのプログラム（シェルスクリプト）が `~/robot_project_ai`ディレクトリに配置されていますので，そのディレクトリまで移動し，シェルスクリプトを起動します．

```bash
cd ~/Documents/robot_project_ai
./run_yolo_pose.sh
```

プログラムを起動し，正常にカメラが動作していれば以下のように表示されます．以上で姿勢推定プログラムが起動し，その結果がROSのTopicとしてPublishされています．

```txt
[INFO] [1795572914.542711781] [yolo_hailo_publisher]: HEF 読み込み完了 (入力 640x640) / カメラ /dev/video0
```

> [!NOTE]
> カメラの読み込みに失敗した場合は，カメラの接続や起動スクリプトに記述されているカメラのデバイス名を確認してください．
> カメラのデバイス名は， `run_obj_detection.sh` の以下の部分です．
> ```bash
> CAMERA_DEVICE=/dev/video0
> ```
>
> カメラデバイス名を確認する場合は以下のコマンドを実行し， `C270 HD WEBCAM` と書かれている部分に記載されている `/dev/videoX` (Xは数字)を確認してください．
> ```bash
> # デバイス一覧を表示するコマンド
> v4l2-ctl --list-devices
> ```

### 結果の確認
[9.2 物体認識を使ってみよう](/tutorials/tutorial9.2.md)のときと同様，rqtを開き，Topicを表示させてみましょう．

## 手首の座標を取得してみる
例として，Publishされている姿勢推定結果をSubscribeして右手首の画像中の座標を取得するプログラムを動かしてみましょう．以下のようなコードで右手首の座標を取得できます．

なお，このプログラムは自分のVirtualBox内のUbuntuで実行します．

```py
#!/usr/bin/env python3
"""姿勢推定トピックから右手首の座標を受信して端末に表示する。"""

import sys

import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray


class RightWristSubscriber(Node):
    def __init__(self):
        super().__init__("right_wrist_subscriber")

        # 信頼度がこの値未満の右手首は表示しない．
        self.declare_parameter("confidence_threshold", 0.5)
        self.confidence_threshold = float(
            self.get_parameter("confidence_threshold").value
        )

        # 姿勢推定ノードが配信する関節点の配列を購読する．
        self.subscription = self.create_subscription(
            Detection2DArray,
            "/pose/keypoints",
            self.on_keypoints,
            10,
        )
        self.get_logger().info("/pose/keypoints を購読中")

    def on_keypoints(self, msg: Detection2DArray) -> None:
        """受信した関節点から右手首を選び，座標を端末に表示する．"""
        points = []

        for detection in msg.detections:
            # 各関節点の種類と信頼度は，results 内の hypothesis に格納されている．
            if not detection.results:
                continue

            hypothesis = detection.results[0].hypothesis

            # COCO の関節名が right_wrist の点だけを対象にする．
            if hypothesis.class_id != "right_wrist":
                continue

            # 推定の信頼度が指定した閾値より低い場合は表示しない．
            if hypothesis.score < self.confidence_threshold:
                continue

            # 座標は元画像上のピクセル単位で，原点は画像の左上である．
            # 人物 ID は同じフレーム内で人物と関節を対応付ける値であり，追跡 ID ではない．
            person_id = detection.id or "不明"
            x = detection.bbox.center.position.x
            y = detection.bbox.center.position.y
            points.append(
                f"人物 ID: {person_id}  座標: x={x:.1f}, y={y:.1f} px"
                f"  信頼度: {hypothesis.score:.2f}"
            )

        # 最新フレームの結果を表示するため，端末を消去してから内容を書き直す．
        lines = [
            "右手首の位置（画像上のピクセル座標）",
            f"frame_id: {msg.header.frame_id}",
            "",
        ]

        # 閾値以上の右手首が見つからなかった場合も，状態を表示する．
        lines.extend(points or [
            f"信頼度 {self.confidence_threshold:.2f} 以上の右手首は検出されていない"
        ])

        sys.stdout.write("\033[2J\033[H" + "\n".join(lines) + "\n")
        sys.stdout.flush()


def main():
    # ROS 2 ノードを初期化し，メッセージを受信し続ける．
    rclpy.init()
    node = RightWristSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Ctrl+C で終了した場合は，後続の終了処理へ進む．
        pass
    finally:
        # 終了時にノードと ROS 2 のリソースを解放する．
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
```