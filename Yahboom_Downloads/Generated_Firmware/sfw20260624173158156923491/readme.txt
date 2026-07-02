1. For detailed information about the SDK's components, features, and development, please refer to the SDK documentation for the corresponding chip series in the Software Development section of the Docume
   Taking CI13060 as an example, the reference link is as follows: https://document.chipintelli.com/%E8%BD%AF%E4%BB%B6%E5%BC%80%E5%8F%91/SDK/CI130X%E8%8A%AF%E7%89%87SDK/CI-SDK-Offline/

2. If you need to modify and adjust the relevant algorithm parameters in the SDK, please refer to the SDK documentation for the corresponding chip series in the Software Development section of the Documentation Center.
   Taking AEC as an example, the reference link is as follows:：https://document.chipintelli.com/%E8%BD%AF%E4%BB%B6%E5%BC%80%E5%8F%91/SDK/CI130X%E8%8A%AF%E7%89%87SDK/components/%E5%9B%9E%E5%A3%B0%E6%B6%88%E9%99%A4%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E/

3. If the firmware size exceeds the flash capacity of the selected chip, please try again after switching to a smaller acoustic model, reducing the number of command words or voice prompts, or using a chip with larger flash capacity.

4. If algorithms are enabled, the system provides relatively less memory space for language model. To ensure normal recognition operation, please reduce the number of command words.


The firmware communication protocol is as follows:
你好小智:A5 FA 00 81 01 00 21 FB:A5 FA 00 82 01 00 22 FB
开始检测:A5 FA 00 81 02 00 22 FB:A5 FA 00 82 02 00 23 FB
<前方检测到红色物体>:AA 55 FF 90 FB:AA 55 FF 90 FB
<前方检测到绿色物体>:AA 55 FF 91 FB:AA 55 FF 91 FB
<前方有树木>:AA 55 FF 92 FB:AA 55 FF 92 FB
<前方有红绿灯>:AA 55 FF 93 FB:AA 55 FF 93 FB
<前方有行人>:AA 55 FF 94 FB:AA 55 FF 94 FB
<前方有车辆>:AA 55 FF 95 FB:AA 55 FF 95 FB
<前方有台阶>:AA 55 FF 96 FB:AA 55 FF 96 FB
<前方有障碍物>:AA 55 FF 97 FB:AA 55 FF 97 FB
<请注意避让>:AA 55 FF 98 FB:AA 55 FF 98 FB
<检测到摔倒>:AA 55 FF 99 FB:AA 55 FF 99 FB
<正在发送求救短信>:AA 55 FF 9A FB:AA 55 FF 9A FB
<定位成功>:AA 55 FF 9B FB:AA 55 FF 9B FB
<系统准备就绪>:AA 55 FF 9C FB:AA 55 FF 9C FB
