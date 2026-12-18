# lg580p_gnss_driver

## LG580P の測位・方位データ

[ノード本体](lg580p_gnss_driver/lg580p_node.py) は受信機とシリアル通信し、NTRIP クライアントから届く `/ntrip_rtcm` を受信機に転送する。

```bash
ros2 launch lg580p_gnss_driver lg580p_gnss.launch.py
```

別端末で環境を読み込み、`ros2 topic hz /gnss/solution` で更新周期を確認する。位置と方位の確認には `/gnss_odom`、`/heading_imu`、`/navsatfix` も使える。補正情報が届かないときは `/gngga` と `/ntrip_rtcm` の配信状況を確認する。
