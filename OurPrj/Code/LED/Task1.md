# 1.前期无效工作

1. 根据项目导向选了一个文字教程跟练[基于STM32F103入门1——点亮LED灯_multisim模拟一个stm32开关控制8个led的颜色-CSDN博客](https://blog.csdn.net/weixin_47457689/article/details/119395069)

2. 第一个难点就是在Startup这一步卡住了，这个教程没有提供文件地址，我也没有找到。

3. 于是上网查阅资料

   [解决keil5 MDK里新建工程无启动文件的情况_keil5新建工程没有startup-CSDN博客](https://blog.csdn.net/qq_45745192/article/details/104979678)

   这个时候由于我还没有明白不同型号的stm32板子是有很大差别的，于是在这一步卡死了，因为我第一次买的板子是f401，它的device标签下根本没有Startup选项

4. 继续寻找，我此时决定不用系统设置，直接添加文件解决问题

   [STM32安装Keil5、芯片支持包、startup启动文件(启动过程、冷热启动)、建立工程、ST-LINK烧写步骤_keil5启动文件-CSDN博客](https://blog.csdn.net/zhuguanlin121/article/details/118466221)

   从这个教程里找到了启动文件，但是依然对stm32一无所知，感觉无从下手

# 2.正式探索

1. 跟着江科大的视频[[2-2\] 新建工程_哔哩哔哩_bilibili](https://www.bilibili.com/video/BV1th411z7sn?spm_id_from=333.788.player.switch&vd_source=5e93d8a9ae2178d64d0b6f8ef8872e81&p=4)准备先对stm32做一个大致的了解，换了它推荐的f103c8t6，准备逐步先进行跟练并对stm32有一个大致的把握。

2. 新的问题出现了，我的st-link找不到了。在紧急重新购置了之后，我首先尝试了能否有替代方案。我试着用usbTottl烧录程序，但是得到了报错的结果，在查阅网页[STM32使用USB转TTL工具（CH340）烧录程序_usb转ttl怎么烧录程序-CSDN博客](https://blog.csdn.net/gr1423428723/article/details/136479384)后得知，keil并不支持通过串口直接烧录程序，需要借助其它软件

3. 借来了stlink使用，编译时一切正常，但烧录时报错![屏幕截图 2025-09-07 165430](D:\Users\33702\Pictures\Screenshots\屏幕截图 2025-09-07 165430.png)![屏幕截图 2025-09-07 170130](D:\Users\33702\Pictures\Screenshots\屏幕截图 2025-09-07 170130.png)

   查阅网页[keil报错：connection refused due to device mismatch 和 invalid rom table_connection refused due to device mismatch! device -CSDN博客](https://blog.csdn.net/2301_80317247/article/details/142708816)成功解决。

4. 查询函数定义时报错![image-20250908103532747](C:\Users\33702\AppData\Roaming\Typora\typora-user-images\image-20250908103532747.png)

   [KEIL MDK 提示“no browse info for symbol in this context” - 知乎](https://zhuanlan.zhihu.com/p/645110036)

   根据此网页提供的方式解决

5. 继续报错![image-20250908103639802](C:\Users\33702\AppData\Roaming\Typora\typora-user-images\image-20250908103639802.png)

   查阅了很多资料没有解决，最后偶然发现是没有保存代码所以无法跳转

6. 连好电路后stlink失效了，重启和重新安装启动程序都没有解决，最后发现是供电不足，给stm32单独供电后顺利烧录了程序。

7. 反复调试发现代码无效，发现是没有开启reset to start功能，需要手动reset

8. reset后发现代码不亮，等待后亮起：延时时长设置的太久了！

9. 缩短延时时长后顺利让LED闪烁



*郭涵怡-完工于9.11*