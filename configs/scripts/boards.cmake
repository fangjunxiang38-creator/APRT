# 在下方板级循环中调用，使用当前 _board 及其 config.hpp 内容 _resources。
# none 转为空资源；其他名称必须由该板导出。
function(config_resource out kind key)
    config_json(name GET boards ${_board} ${key})
    config_json(type TYPE boards ${_board} ${key})
    if(NOT type STREQUAL "STRING" OR NOT name MATCHES "^[a-z][a-z0-9_]*$")
        message(FATAL_ERROR "boards.${_board}.${key}: expected a resource name")
    endif()
    if(NOT name STREQUAL "none" AND
       NOT _resources MATCHES "inline constexpr ${kind}::config ${name}\\{")
        message(FATAL_ERROR "boards.${_board}.${key}: unknown ${kind} resource '${name}'")
    endif()
    set(value "bsp::peripherals::${name}")
    if(name STREQUAL "none")
        set(value "bsp::${kind}::config{}")
    endif()
    if(kind STREQUAL "spi")
        set(value "bsp::spi::handle::${name}")
    endif()
    set(${out} "${value}" PARENT_SCOPE)
endfunction()

function(config_pwm_output key)
    set(channel_path "${key}_channel")
    if(ARGC EQUAL 2)
        set(channel_path "${key}_channels" "${ARGV1}")
    endif()
    config_resource(timer pwm "${key}_timer")
    config_json(timer_name GET boards ${_board} "${key}_timer")

    if(timer_name STREQUAL "none")
        config_integer(channel 0 0 boards ${_board} ${channel_path})
        set(channel_cpp "bsp::pwm::channel::none")
        set(clock_hz 0)
    else()
        config_integer(channel 1 4 boards ${_board} ${channel_path})

        string(REGEX MATCH
            "pwm::config ${timer_name}\\{([0-9]+)U,[^}]+, (0x[0-9A-Fa-f]+)U"
            timer_decl "${_resources}")
        if(NOT timer_decl)
            message(FATAL_ERROR "Cannot read PWM configuration for ${_board}.${timer_name}")
        endif()

        set(clock_hz "${CMAKE_MATCH_1}")
        set(channel_mask "${CMAKE_MATCH_2}")
        math(EXPR available "${channel_mask} & (1 << (${channel} - 1))")
        if(NOT available)
            message(FATAL_ERROR "${_board}.${timer_name}: CH${channel} is not configured")
        endif()

        if((_board STREQUAL "h723_mc02" AND timer_name STREQUAL "tim3") OR
           (_board STREQUAL "f407_cboard" AND timer_name STREQUAL "tim10" AND _heater_enabled))
            message(FATAL_ERROR "${key} cannot use the BMI088 heater timer")
        endif()

        set(channel_cpp "bsp::pwm::channel::ch${channel}")
    endif()

    set(_${key}_timer "${timer}" PARENT_SCOPE)
    set(_${key}_channel "${channel_cpp}" PARENT_SCOPE)
    set(_${key}_timer_name "${timer_name}" PARENT_SCOPE)
    set(_${key}_clock_hz "${clock_hz}" PARENT_SCOPE)
endfunction()

function(check_servo_frequency timer_name clock_hz)
    string(TOUPPER "${timer_name}" timer)
    set(ioc "${_config_dir}/../boards/cubemx/${_board}/${_board}.ioc")

    # 当前板子的舵机使用向上计数。CubeMX 采用默认模式时会省略此项。
    file(STRINGS "${ioc}" mode REGEX "^${timer}\\.CounterMode=")
    if(mode AND NOT mode STREQUAL "${timer}.CounterMode=TIM_COUNTERMODE_UP")
        message(FATAL_ERROR "${_board}.${timer}: servo requires up-counting PWM")
    endif()

    # 从 .ioc 读取两个寄存器值。CubeMX 可写成 167，也可写成 168-1。
    foreach(field IN ITEMS Prescaler Period)
        file(STRINGS "${ioc}" line REGEX "^${timer}\\.${field}=")
        if(NOT line AND field STREQUAL "Prescaler")
            set(Prescaler 0)
        elseif(line MATCHES "^[^=]+=([0-9]+([ ]*-[ ]*1)?)$")
            math(EXPR ${field} "${CMAKE_MATCH_1}")
        else()
            message(FATAL_ERROR "${_board}.${timer}: cannot read ${field} from ${ioc}")
        endif()
    endforeach()

    # 50 Hz × 每个 PWM 周期消耗的定时器时钟数，应等于定时器时钟频率。
    math(EXPR required_clock "50 * (${Prescaler} + 1) * (${Period} + 1)")
    if(NOT required_clock EQUAL clock_hz)
        message(FATAL_ERROR
            "${_board}.${timer}: servo requires 50 Hz PWM "
            "(timer clock=${clock_hz} Hz, PSC=${Prescaler}, ARR=${Period})")
    endif()
endfunction()

# 两块板都写入生成头；当前 BOARD 的后端选择同时导出给构建系统。
if(NOT DEFINED BOARD)
    set(BOARD "f407_cboard")
endif()
set(_boards "")
foreach(_board IN ITEMS h723_mc02 f407_cboard)
    file(READ "${_config_dir}/../boards/wrapper/${_board}/include/config.hpp" _resources)
    if(_board STREQUAL "h723_mc02")
        set(_condition "#if defined(STM32H723xx)")
        set(_can_names "^(none|fdcan[123])$")
    else()
        set(_condition "#elif defined(STM32F407xx)")
        set(_can_names "^(none|can[12])$")
    endif()
    config_json(_dm_bus GET boards ${_board} dmimu_can)
    if(NOT _dm_bus MATCHES "${_can_names}")
        message(FATAL_ERROR "boards.${_board}.dmimu_can: unsupported CAN resource")
    endif()
    config_json(_ahrs_device GET boards ${_board} ahrs_device)
    if(_ahrs_device STREQUAL "none")
        set(_ahrs_backend 0)
    elseif(_ahrs_device STREQUAL "bmi088")
        set(_ahrs_backend 1)
    elseif(_ahrs_device STREQUAL "dmimu")
        set(_ahrs_backend 2)
        if(_dm_bus STREQUAL "none")
            message(FATAL_ERROR "boards.${_board}: DMIMU AHRS requires dmimu_can")
        endif()
    else()
        message(FATAL_ERROR "boards.${_board}.ahrs_device: expected none/bmi088/dmimu")
    endif()
    config_json(_chassis_bus GET boards ${_board} chassis_can)
    if(NOT _chassis_bus MATCHES "${_can_names}")
        message(FATAL_ERROR "boards.${_board}.chassis_can: unsupported CAN resource")
    endif()
    if(_board STREQUAL BOARD AND _chassis_outputs_enabled AND _chassis_bus STREQUAL "none")
        message(FATAL_ERROR "boards.${_board}: chassis outputs require chassis_can")
    endif()
    if(_ahrs_backend EQUAL 2 AND _chassis_bus STREQUAL _dm_bus)
        message(FATAL_ERROR "boards.${_board}: chassis_can conflicts with active dmimu_can")
    endif()

    config_bool(_heater_enabled boards ${_board} bmi088_heater_enabled)
    config_float(_thermal_target 20 60 boards ${_board} bmi088_thermal target)
    foreach(_duty IN ITEMS boost reboost approach_start approach_end hold_max)
        config_float(_thermal_${_duty} 0 1 boards ${_board} bmi088_thermal ${_duty})
    endforeach()
    foreach(_gain IN ITEMS kp ki kd)
        config_float(_thermal_${_gain} 0 10000 boards ${_board} bmi088_thermal ${_gain})
    endforeach()
    config_float(_thermal_max_out 0 999 boards ${_board} bmi088_thermal max_out)
    config_resource(_rfid_uart usart rfid_uart)
    config_pwm_output(buzzer)
    config_json(_servo_kind TYPE boards ${_board} servo_channels)
    config_json(_servo_count LENGTH boards ${_board} servo_channels)
    if(NOT _servo_kind STREQUAL "ARRAY" OR NOT _servo_count EQUAL 4)
        message(FATAL_ERROR "boards.${_board}.servo_channels: expected four channels")
    endif()

    set(_servo_channels "")
    foreach(_i RANGE 0 3)
        config_pwm_output(servo ${_i})

        if(NOT _servo_timer_name STREQUAL "none" AND
           _servo_channel IN_LIST _servo_channels)
            message(FATAL_ERROR "boards.${_board}.servo_channels: duplicate channel")
        endif()

        list(APPEND _servo_channels "${_servo_channel}")
    endforeach()
    list(JOIN _servo_channels ", " _servo_channels_cpp)

    if(NOT _servo_timer_name STREQUAL "none" AND
       _servo_timer_name STREQUAL _buzzer_timer_name)
        message(FATAL_ERROR "Servo and buzzer cannot share ${_board}.${_servo_timer_name}")
    endif()

    if(NOT _servo_timer_name STREQUAL "none")
        check_servo_frequency("${_servo_timer_name}" "${_servo_clock_hz}")
    endif()
    
    config_resource(_referee_uart usart referee_uart)
    foreach(_remote IN ITEMS dr16 vt03)
        config_bool(_enable_${_remote} boards ${_board} remoter_${_remote}_enabled)
        if(_enable_${_remote})
            set(_remote_${_remote} 1)
        else()
            set(_remote_${_remote} 0)
        endif()
    endforeach()
    config_resource(_ui_uart usart ui_uart)
    config_resource(_dr16_uart usart dr16_uart)
    config_resource(_vt03_uart usart vt03_uart)
    config_resource(_vision_uart usart vision_uart)
    config_resource(_ps2_cs gpio ps2_cs)
    config_resource(_ps2_spi spi ps2_spi)
    config_bool(_ps2_gpio_enabled boards ${_board} ps2_gpio_enabled)
    config_bool(_enable_ps2 boards ${_board} ps2_spi_enabled)
    set(_remote_ps2 0)
    if(_enable_ps2)
        set(_remote_ps2 1)
    endif()

    if(_enable_dr16 AND _dr16_uart STREQUAL "bsp::usart::config{}")
        message(FATAL_ERROR "DR16 requires a UART")
    endif()
    if(_enable_vt03 AND _vt03_uart STREQUAL "bsp::usart::config{}")
        message(FATAL_ERROR "VT03 requires a UART")
    endif()
    if(_enable_dr16 AND _enable_vt03 AND _dr16_uart STREQUAL _vt03_uart)
        message(FATAL_ERROR "DR16 and VT03 require different UARTs")
    endif()
    if((_enable_dr16 AND _referee_uart STREQUAL _dr16_uart) OR
       (_enable_vt03 AND _referee_uart STREQUAL _vt03_uart))
        message(FATAL_ERROR "Referee and remoter must not share RX ownership")
    endif()
    if(_enable_ps2)
        if(_ps2_cs STREQUAL "bsp::gpio::config{}")
            message(FATAL_ERROR "PS2 requires CS")
        endif()
        if(_ps2_spi STREQUAL "bsp::spi::handle::none")
            message(FATAL_ERROR "PS2 requires a hardware SPI")
        endif()
    endif()
    if(NOT _rfid_uart STREQUAL "bsp::usart::config{}")
        if(_rfid_uart STREQUAL _referee_uart OR _rfid_uart STREQUAL _ui_uart OR
           (_enable_dr16 AND _rfid_uart STREQUAL _dr16_uart) OR
           (_enable_vt03 AND _rfid_uart STREQUAL _vt03_uart))
            message(FATAL_ERROR "RFID UART must not share UI/referee/remoter ownership")
        endif()
        config_json(_uart_name GET boards ${_board} rfid_uart)
        if(NOT _resources MATCHES "usart::config ${_uart_name}\\{[^}]+true")
            message(FATAL_ERROR "RFID UART requires RX DMA")
        endif()
    endif()
    if(_rfid_uart STREQUAL "bsp::usart::config{}" OR _buzzer_timer STREQUAL "bsp::pwm::config{}")
        message(FATAL_ERROR "RFID service requires boards.${_board}.rfid_uart and buzzer_timer")
    endif()

        # 视觉串口同时使用收发，要求独占。
    if(NOT _vision_uart STREQUAL "bsp::usart::config{}")
        if(_vision_uart STREQUAL _rfid_uart OR
           _vision_uart STREQUAL _referee_uart OR
           _vision_uart STREQUAL _ui_uart OR
           (_enable_dr16 AND _vision_uart STREQUAL _dr16_uart) OR
           (_enable_vt03 AND _vision_uart STREQUAL _vt03_uart))
            message(FATAL_ERROR "boards.${_board}.vision_uart: UART is already assigned")
        endif()
    endif()

    # Export the same validated choices to CMake for the selected board.
    if(_board STREQUAL BOARD)
        set(USER_AHRS_DEVICE "${_ahrs_device}")
        set(USER_REMOTER_DR16 ${_remote_dr16})
        set(USER_REMOTER_VT03 ${_remote_vt03})
        set(USER_REMOTER_PS2 ${_remote_ps2})
    endif()
    config_json(_pin_count LENGTH boards ${_board} ps2_gpio_pins)
    if(NOT _pin_count EQUAL 4)
        message(FATAL_ERROR "ps2_gpio_pins must contain four entries")
    endif()

    set(_ps2_values "")
    set(_used_ps2_pins "")

    foreach(_i RANGE 0 3)
        config_json(_port GET boards ${_board} ps2_gpio_pins ${_i} port)
        config_integer(_pin 0 15 boards ${_board} ps2_gpio_pins ${_i} pin)

        if(NOT _port MATCHES "^(none|[a-i])$" OR
           (_board STREQUAL "h723_mc02" AND _port MATCHES "^[fgi]$"))
            message(FATAL_ERROR "Unsupported PS2 GPIO port")
        endif()

        if(_ps2_gpio_enabled)
            if(_port STREQUAL "none" OR "${_port}${_pin}" IN_LIST _used_ps2_pins)
                message(FATAL_ERROR "PS2 requires four distinct GPIO pins")
            endif()

            string(TOUPPER "${_port}" _port_upper)
            file(STRINGS "${_config_dir}/../boards/cubemx/${_board}/${_board}.ioc"
                _pin_owner REGEX "^P${_port_upper}${_pin}(-[^.]*)?\\.Signal=")

            if(_pin_owner)
                message(FATAL_ERROR "PS2 pin is already assigned in CubeMX: ${_pin_owner}")
            endif()

            list(APPEND _used_ps2_pins "${_port}${_pin}")
        endif()

        string(APPEND _ps2_values "{bsp::gpio::port::${_port}, ${_pin}}, ")
    endforeach()
    string(CONFIGURE [=[
@_condition@
#define USER_AHRS_DEVICE @_ahrs_backend@
#define USER_REMOTER_DR16 @_remote_dr16@
#define USER_REMOTER_VT03 @_remote_vt03@
#define USER_REMOTER_PS2 @_remote_ps2@
inline constexpr char ahrs_device[] = "@_ahrs_device@";
inline constexpr bool bmi088_heater_enabled = @_heater_enabled@;
inline constexpr imu::bmi088_thermal bmi088_thermal{@_thermal_target@, @_thermal_boost@,
    @_thermal_reboost@, @_thermal_approach_start@, @_thermal_approach_end@, @_thermal_hold_max@,
    @_thermal_kp@, @_thermal_ki@, @_thermal_kd@, @_thermal_max_out@};
inline constexpr bsp::can::config dmimu_can{bsp::can::handle::@_dm_bus@, bsp::can::id_type::standard};
inline constexpr bsp::can::config chassis_can{bsp::can::handle::@_chassis_bus@};
inline constexpr auto servo_timer = @_servo_timer@;
inline constexpr bsp::pwm::channel servo_channels[4]{@_servo_channels_cpp@};
inline constexpr auto rfid_uart = @_rfid_uart@;
inline constexpr auto vision_uart = @_vision_uart@;
inline constexpr buzzer::config rfid_buzzer{@_buzzer_timer@,
    @_buzzer_channel@, @_rfid_buzzer_period_us@,
    @_rfid_buzzer_on_ms@, @_rfid_buzzer_gap_ms@};
inline constexpr auto referee_uart = @_referee_uart@;
inline constexpr bool remoter_dr16_enabled = @_enable_dr16@;
inline constexpr bool remoter_vt03_enabled = @_enable_vt03@;
inline constexpr bool remoter_ps2_enabled = @_enable_ps2@;
inline constexpr auto ui_uart = @_ui_uart@;
inline constexpr auto dr16_uart = @_dr16_uart@;
inline constexpr auto vt03_uart = @_vt03_uart@;
inline constexpr bsp::gpio::config ps2_cs{(@_ps2_cs@).instance,
    (@_ps2_cs@).pin, bsp::active_level::low};
inline constexpr auto ps2_spi = @_ps2_spi@;
inline constexpr bool ps2_gpio_enabled = @_ps2_gpio_enabled@;
inline constexpr bsp::gpio::config ps2_gpio_pins[4]{@_ps2_values@};
]=] _branch @ONLY)
    string(APPEND _boards "${_branch}")
endforeach()
