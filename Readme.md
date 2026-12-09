# macOS 交叉编译（GCC ARM 10.2）

当前目标为 Linux AArch64。Apple Silicon Mac 通过 Docker Desktop 运行 Arm 官方
`gcc-arm-10.2-2020.11-x86_64-aarch64-none-linux-gnu` 工具链，需要先启动 Docker。

```sh
# 查看编译器版本
./scripts/gcc-arm-10.2 g++ --version

# 编译并检查 ELF 架构
./scripts/build-aarch64.sh
```

产物为 `build/aarch64/TEST_COMMUNICATION`，复制到目标 Linux 板运行。
工具链保存在 `.toolchains/`，上述两个目录均不提交到 Git。
编译脚本使用 `-pthread` 链接线程库。

重新安装工具链时，在项目根目录执行：

```sh
mkdir -p .toolchains/downloads
curl -fL --retry 2 \
  https://developer.arm.com/-/media/Files/downloads/gnu-a/10.2-2020.11/binrel/gcc-arm-10.2-2020.11-x86_64-aarch64-none-linux-gnu.tar.xz \
  -o .toolchains/downloads/gcc-arm-10.2-2020.11-x86_64-aarch64-none-linux-gnu.tar.xz
tar -xJf .toolchains/downloads/gcc-arm-10.2-2020.11-x86_64-aarch64-none-linux-gnu.tar.xz -C .toolchains
docker pull --platform linux/amd64 ubuntu:22.04
```

默认使用 Docker Desktop 内置 CLI；其他安装方式可设置 `DOCKER` 为 CLI 路径。
编译器输出是 Linux ELF，需在目标板验证系统库兼容性和串口功能。

# 日常测试操作步骤：

1. 临时关闭xiaoyu进程，防止串口干扰（重启之后就会重新启动xiaoyu进程）
    ssh radxa@10.65.224.117     密码：radxa235    或者radxa
    ssh linaro@10.31.244.2      密码: linaro
    sudo systemctl stop xiaoyu

2. 把本项目下载到 ～ 目录下

3. 进入 文件夹TESTCOMMUNICATION，
‘’‘
   ~/TestCommunication/TEST_COMMUNICATION
’‘’

4. 如果需要修改参数，直接进config.ini修改
    
    












5. 交互式运行程序（输入命令执行功能，输入 quit 退出）
‘’’
   cd ~/TestCommunication/TEST_COMMUNICATION
   make TEST_COMMUNICATION
   ./TEST_COMMUNICATION
‘’’

   也可以一步到位指定串口（覆盖config.ini）：
‘’’
   ./TEST_COMMUNICATION /dev/ttyS6 115200 500000
‘’’

# 交互式命令行使用说明（程序运行后直接敲命令）：

‘’’
  [电机速度]
    motor <left> <right>     设置左右轮速度并立即发送，例: motor 100 -100
    stop                     左右轮速度清零（停止）
  [下位机控制命令]
    mower_on / mower_off     割草电机开 / 关
    alarm_off                关闭报警
    cut_height_query         查询割草高度
    cut_height_set <n>       设置割草高度，例: cut_height_set 40
    pin_code_query           查询 PIN 码
    read_eeprom              读取 EEPROM
    threshold <rain> <tilt> <coef>   设置雨量/倾角/碰撞阈值
    voltage <recharge> <full>        设置回充电压/满电电压
    hdver <hex>              设置控制板硬件版本，例: hdver 0x01020304
    get_rtc / set_rtc        读取 RTC / 用本机时间设置 RTC
    sleep                    发送休眠时间表（时间戳取自 config.ini）
    raw <hex bytes>          发送任意原始字节，例: raw 3B 4F 5D 6E 03 03 01 00
  [运行控制]
    show | status            显示当前运行状态
    reload                   重新读取 config.ini
    auto on|off              定时自动发送（按 config.ini 内容）开关，默认 off
    stream on|off            周期发送电机速度帧开关，默认 on
    verbose on|off           打印原始收发数据开关，默认 off
    interval <us>            设置周期发送间隔（微秒）
    help | ?                 显示本帮助
    quit | exit | q          退出程序
‘’’

说明：
- 默认只响应手工命令；需要原来的「按 config.ini 定时发送」时用 `auto on` 打开。
- `stream` 默认开启，会按 `send_interval_us` 周期发送电机速度帧（保活）。
- `auto on` 时每个周期重新读取配置中的轮速和命令参数，保存配置后无需重启；此模式下 `motor` / `stop` 设置的轮速会在下一周期被配置值覆盖。需要持续手动控制轮速时先执行 `auto off`。
- `auto off` 时，修改配置中的轮速需执行 `reload` 才会生效；`stream off` 会暂停周期轮速发送。
- 串口收到的数据解析后自动打印（Left/Right RPM、Yaw、阈值、版本等）。

# （这个章节仅仅码农需要）如何修改代码变成 自己要发送的上下位机命令：
1. 设置上下位机通信要输入的消息内容如下：
‘’‘
unsigned char motor_buffer[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00};	//Speed=0 from smart to stm32 speed
unsigned char cmd_alarm_off[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x07, 0x00, 0x04, 0x01, 0x00, 0x00, 0x00, 0x61};	//alarm_off command from smart to stm32  
unsigned char cut_height_query[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x07, 0x00, 0x08, 0x64};	//cut_height_query command from smart to stm32  
‘’‘
增加程序中发送的对应的buffer如上面，修改对应发送的长度。

然后在 MotorTestDirect.cpp 里做两件事（现在的结构已经把每个命令拆成了独立函数）：
a) 增加一个发送函数，例如：
‘’‘
void sendXXX() {
    // 填值 + 校验和
    xxx_buf[N] = (unsigned char)(CalBufferSum(xxx_buf, sizeof(xxx_buf)) & 0xFF);
    serialWrite(xxx_buf, sizeof(xxx_buf));      // 统一走 serialWrite，线程安全
}
‘’‘
b) 在 command_loop() 里加一条命令分支（用户输入 xxx 时调用 sendXXX()）；
   如果还要支持 config.ini 定时自动发送，就在 auto_send_loop() 里按 65535 开关调用它。


2. 修改 Makefile，按顺序往下添加。

‘’‘
TEST_COMMUNICATION: MotorTestDirect.cpp
‘’‘

修改之后进行编译
‘’‘
make TEST_COMMUNICATION 
‘’‘
生成的TEST_MOTOR_Direct 就是最终生成的可执行文件


3. 编译 
make TEST_COMMUNICATION


4. 如何检查是否已经正确往串口发送数据
timeout 5 strace -f ./TEST_COMMUNICATION /dev/ttyS6 115200 500000 > /tmp/strace3.txt 2>&1
grep "write(3" /tmp/strace3.txt




# 这个章节仅仅在新板子使用之前注意事项（镜像的板子请忽略）：

1. 先登录你的额机器，登录内网frp机器后查清楚 机器在实验室内的IP地址
ssh radxa@10.65.224.117     密码：radxa235    或者radxa
ssh linaro@10.31.244.2      密码: linaro

ssh linaro@192.168.1.*** 密码：linaro

2. 先检查系统的串口是否已经打开！！！！
   ls /dev/ttyS*


3. 确认设置当前使用客户的权限(必须有dialout)，否则需要执行和检查如下操作
radxa@xiaoyu:~/Final_Motor_Module_Test_yuxiao/TestMotorTiny$ sudo usermod -aG dialout xiaoyu
radxa@xiaoyu:~/Final_Motor_Module_Test_yuxiao/TestMotorTiny$ groups xiaoyu
radxa : radxa dialout sudo
sudo chmod 777 /dev/ttyS6
