# capture 独立棋盘格采集

远端工程：/home/rm-071/Wangsuyu/sp_vision_25-main-3。
已下载本次远端capture.cpp至capture.cpp.before。
准备变更：移除控制板/IMU依赖，复用configs/intrinsics.yaml的11×8/10 mm参数，s保存原始PNG、q退出、排他创建避免覆盖旧照片。
计划日志目录：工程下capture_chessboard_20260921；build.log/build.exit记录编译，test.log/test.exit记录离线检查，camera.log记录实机检查。
远端原文件备份完成，源文件及回归测试上传后逐字节校验通过。已启动capture及独立回归测试编译，待读取build.exit和test.exit。
实机发现GTK的窗口可见性查询导致提前退出，已去掉该查询，保留q/Esc/Ctrl+C退出。
最终重新编译及离线回归均退出0，覆盖88角点、空白图、无损原图保存、重启不覆盖及写入失败。
真实相机窗口为IsViewable；通过定向桌面按键测试，s保存两张1440×1080 PNG（1800848、1800421字节），q正常退出0，window_check.exit=0。测试照片放在远端capture_chessboard_20260921/photos，未混入用户标定目录。
已完成本轮修改、编译、回归和采集保存验收；真实棋盘采集及内参求解需用户摆放棋盘后操作。
