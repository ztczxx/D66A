namespace cpp hr.service


// Command  服务
// 执行命令
struct CommandRequest{
    1: string command // 命令
    2: string data // 数据
}

// 执行命令结果
struct CommandResponse{
    1: i32 code // 状态码 0 成功 -1 命令不存在 -2 运行错误(大部分原因是因为命令未执行成功又执行新的命令) 正常命令执行后返回0 并查看发布订阅的结果(命令需要比对,因为有可能是上一次的运行结果)
    2: string data // 数据
    3: i32 state // 状态 运行的状态 未使用
    4: i32 sub_state // 子状态　未使用
}

// DeviceStatus 设备状态服务
// 设备状态请求
struct DeviceStatusRequest{
    1: i32 command
    2: string data
}

// 数字输入字典
struct InputDict{
    1: string name
    2: i32 index
    3: string notes
    4: bool is_enable
}
// 数字输入
struct DigitalInput{
    1: i32 code
    2: bool is_valid
    3: string value
    4: list<InputDict> dict_list
}

// 数字输出字典
struct OutputDict{
    1: string name
    2: i32 index
    3: string notes
    4: bool is_enable
}
// 数字输出
struct DigitalOutput{
    1: i32 code
    2: bool is_valid
    3: string value
    4: list<OutputDict> dict_list
}

// 距离传感器
struct DistanceSensor{
    1: i32 code
    2: bool is_valid
    3: i32 value
}

// 伺服电机内部值
struct ServoValue{
    1: i16 fault_code    // ui16
    2: i16 speed         // i16 
    3: i32 position      // i32
    4: i16 servo_id      // i16
    5: i16 torque        // i16 -300 - 300
    6: i16 di            // u16   
    7: i64 ts            // i64
}

// 伺服电机
struct Servo{
    1: i32 code
    2: bool is_valid
    3: list<ServoValue> values
}

// 电池值
struct BatteryValue{
    1: i32 id;
    2: string name;
    3: bool valid;
    4: list<string> owners; ///< 电池拥有者
    5: i16 level;                  ///< 电量百分比
    6: i16 temperature;             ///< 温度值 电池后一位小数　　-500 - 1000
    7: i16 current;                 ///< 充电电流值 ma
    8: i16 voltage;                ///< 电压值 mv
    9: i16 status_code;            ///< 状态码
    10: i16 storage_cycle;         ///< 存储周期
    11: i64 ts;
}

// 电池组
struct Battery{
    1: i32 code
    2: bool is_valid
    3: list<BatteryValue> values
}
// 温湿度
struct TemperatureHumidityValue{
    1: i16 id
    2: string name
    3: i16 temperature
    4: i16 humidity
}
struct TemperatureHumidity{
    1: i32 code
    2: bool is_valid
    3: list<TemperatureHumidityValue> values
}


// 风速风向
struct WindSpeedDirectionValue{
    1: i16 id
    2: string name
    3: i16 speed
    4: i16 direction
}

struct WindSpeedDirection{
    1: i32 code
    2: bool is_valid
    3: list<WindSpeedDirectionValue> values
}

// 夹爪
struct ClampingJawValue{
    1: i16 id
    2: string name
    3: i16 torque_reach
    4: i16 position_reach
}

struct ClampingJaw{
    1: i32 code
    2: bool is_valid
    3: list<ClampingJawValue> values
}

// 伺服错误率
struct ServoFailRate{
    1: i32 code
    2: bool is_valid
    3: double value
}

// 伺服点
struct ServoPos{
    1: i32 code
    2: bool is_valid
    3: map<string,bool> values
}

struct Sm45BlStatus{
    1: i16 id
    2: i8 status
    3: double angle
}

// 舵机
struct Sm45Bl{
    1: i32 code
    2: bool is_valid
    3: list<Sm45BlStatus> statuses
}

// 空调
struct AirConditioningValue{
    1: string name
    2: i64 ts
    3: i16 TS; /* 设定温度 0x400*/
    4: i16 TB; /* 超温报警值 0x401*/
    5: i16 T1; /* 用户设定温度下限 0x402 */
    6: i16 T2; /* 用户设定温度上限 0x403*/
    7: i16 TC; /* 温控回差 0x404*/
    8: i16 TA; /* 最高显示温度  0x406         30~99 ℃                     */
    9: i16 DS; /* 加热类型 0x407  0=无 1=热泵 2=电加热                        */
    10:i16 US; /* 制热温度下限 0x408               0 ~ (Ud-1) ℃  （ds=0 时隐藏）*/
    11:i16 UD; /* 制热温度上限 0x409              Ud ~ (TS-tc-1) ℃             */
    12:i16 T0;                  /* 除湿阈值 0x40A  0=无除湿  20~99 %RH                         */
    13:i16 cooling_temperature; // 制冷温度
    14:i16 heating_temperature; // 制热温度
    15:i16 cabinet_temperature; // 柜温
    16:i16 freezing_point; // 冻点
    17:i16 humidity; // 湿度
}
struct AirConditioning{
    1: i32 code
    2: bool is_valid
    3: list<AirConditioningValue> values
}

struct HandOrigin{
    1: i32 code
    2: bool is_valid
    3: i16 value
    4: i64 ts
}

struct UavCalibration{
    1: i32 code
    2: bool is_valid
    3: i64 zero_value // 零值
    4: i64 tolerance // 允许误差值
    5: i64 mm_value   // 每mm值
    6: i64 value // 校准值
    7: i64 ts
}

// 对应 hr::robot::RobotPose
struct RobotArmPose{
    1: i64 timestamp
    2: list<double> joint_positions   // j1..j6
    3: list<double> tcp_pose          // x,y,z,rx,ry,rz
}

// 对应 hr::robot::ActiveTaskSnapshot
// status: 0 None, 1 Pending, 2 Running, 3 Completed, 4 Failed, 5 Unspecified
struct RobotArmActiveTask{
    1: bool has_active
    2: string task_id
    3: i32 status
    4: string path
    5: string message
    6: i32 robot_task_error
}

// 对应 hr::robot::RobotStateSnapshot（机巢侧机械臂状态缓存）
// robot_mode: -2 Unknown .. 9 WaitingCalibration（与 RobotMode 枚举一致）
struct RobotArmStatus{
    1: i32 code
    2: bool is_valid                  // snapshot.valid
    3: i64 updated_ms
    4: bool has_pose
    5: RobotArmPose pose
    6: bool has_robot_mode
    7: i32 robot_mode
    8: bool has_task_status
    9: string task_status             // dashboard Playing/Paused/Stopped 等
    10: RobotArmActiveTask active_task
}

// 设备状态响应
struct DeviceStatusRsponse{
    1: i32 code                         // 状态码
    2: DigitalInput digital_input       // 数字输入
    3: DigitalOutput digital_output     // 数字输出
    4: DistanceSensor distance_sensor   // 距离传感器
    5: Servo servo                      // 伺服电机
    6: Battery battery                  // 电池
    7: TemperatureHumidity temperature_humidity   // 温湿度
    8: WindSpeedDirection wind_speed_direction // 风速风向
    9: ClampingJaw clamping_jaw                // 夹爪
    10: ServoFailRate servo_fail_rate   // 伺服错误率
    11: ServoPos servo_pos;             // 伺服当前点位
    12: Sm45Bl sm45bl                   // 舵机状态
    13: DistanceSensor distance_sensor2   // 距离传感器2
    14: AirConditioning air_conditioning   // 空调
    15: HandOrigin hand_origin            // 机械手回原点方式
    16: UavCalibration y_calibration     // y 校准值
    17: UavCalibration z_calibration     // Z 校准值
    18: RobotArmStatus robot_arm_status // 机械臂状态
}


// ServoControl 伺服控制服务
// 命令                     数据                    功能
// run_to_position         1,10000,500,100        1绝对位置（0相对位置）   运行到10000位置 速度500 加速时间100
// run_to_torque           100                    正力矩100  也可以 -100 负力矩100
// set_zero_position       0                      设置当前点为零点
// stop                    空                     立即停止运行
struct ServoControlRequest{
    1: string command
    2: i16 servo_id
    3: string data
}
// code  解释
// 0    执行成功
// 1    参数错误
// 2    伺服没有发现
// 负数  伺服Modbus errno
struct ServoControlResponse{
    1: i32 code
    2: string data
}

// 控制板服务
// 命令                     数据                    功能
// enable                  1                      使能1脚
// disable                 0                      关闭0脚输出   
struct ControlBoardRequest{
    1: string command
    2: string data
}

// 控制板响应
// code  解释
// 0    执行成功
// 1    参数错误
// 2    伺服modbus errno
struct ControlBoardResponse{
    1: i32 code
    2: string data
}


// DeviceControl 设备控制服务
// 设备控制请求
// 命令                     数据                    功能
// get_air_temp             空调名称                    获得空调设置温度
// set_air_temp             空调名称,i16                   设置空调温度
// open_jaw                 夹爪名称                     夹爪张开
// close_jaw                夹爪名称                     夹爪闭合
struct DeviceControlRequest{
    1: string command
    2: string data
}

// 设备控制响应
struct DeviceControlResponse{
    1: i32 code
    2: string data
}



service Service {
    // 命令             数据  功能
    // set_debug_true  空    开启debug
    // set_debug_false 空    关闭debug
    CommandResponse Command(1:CommandRequest request), // 命令服务
    DeviceStatusRsponse DeviceStatus(1:DeviceStatusRequest request),    // 设备状态服务
    ServoControlResponse ServoControl(1:ServoControlRequest request),   // 伺服控制服务
    ControlBoardResponse ControlBoard(1:ControlBoardRequest request),   // 控制板服务
    DeviceControlResponse DeviceControl(1:DeviceControlRequest request),    // 设备控制服务

}