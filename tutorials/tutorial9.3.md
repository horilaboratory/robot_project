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

### 骨格推定プログラムの実行

次に，物体認識プログラムを起動します．起動するためのプログラム（シェルスクリプト）が `~/robot_project_ai`ディレクトリに配置されていますので，そのディレクトリまで移動し，シェルスクリプトを起動します．

```bash
cd ~/Documents/robot_project_ai
./run_yolo_pose.sh
```

プログラムを起動し，正常にカメラが動作していれば以下のように表示されます．以上で物体認識プログラムが起動し，その認識結果がROSのTopicとしてPublishされています．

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