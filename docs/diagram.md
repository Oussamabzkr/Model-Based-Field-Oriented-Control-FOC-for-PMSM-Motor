```mermaid
flowchart LR
    subgraph SIM["Host PC: Design & Verification"]
        MAT["MATLAB / Simulink<br/>PMSM dq Model & FOC Design"]
        HOST["Host C99 Test Harness<br/>gcc make test (<= 0.0004% FS)"]
        PC["Serial Logger & Python Parity<br/>USART2 CSV + Overlay Plot"]
        MAT -.->|"C99 Math Library"| HOST
    end

    subgraph IN["Hardware Inputs & Debug"]
        SW["Toggle Switch (Interrupteur)<br/>PB12 (Pull-Up) to GND"]
        STLINK["ST-Link V2<br/>SWDIO / SWCLK / 3.3V / GND"]
    end

    subgraph F407["Devebox STM32F407VET6 (168 MHz, FPU)"]
        SWD["SWD Debug<br/>PA13 / PA14"]
        BKIN["TIM1_BKIN (PB12)<br/>Async HW Break (<= 11.9 ns)"]
        TIM1["TIM1 PWM (20 kHz, 500 ns DT)<br/>ARR 4200 / CH4 TRGO (CCR4 4198)"]
        ADC1["ADC1 Injected (PA0, PA1, PA5)<br/>3 Ch @ 1.29 us/ch -> 20 kHz ISR"]
        FOC["Closed-Loop FOC + On-Chip Plant<br/>Ctrl: 5.30 us (891 cyc) | Plant: 4.77 us"]
        UART["USART2 (115200 baud)<br/>PA2 TX / PA3 RX"]

        BKIN -->|"Clears BDTR.MOE"| TIM1
        TIM1 -->|"TRGO"| ADC1
        ADC1 -->|"20 kHz IRQ"| FOC
        FOC -->|"Duty CCR1..3"| TIM1
        FOC -->|"HIL Trace + DWT"| UART
    end

    subgraph OUT["PWM Outputs & Interface"]
        PWM["3-Phase Complementary PWM<br/>HS: PA8, PA9, PA10<br/>LS: PB13, PB14, PB15"]
        TTL["USB-to-TTL (3.3 V)<br/>RX / TX / GND"]
    end

    SW -->|"Active-Low Trip"| BKIN
    STLINK <-->|"SWD"| SWD
    TIM1 --> PWM
    UART <--> TTL
    TTL <-->|"USB"| PC
```