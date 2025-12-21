LED0 EQU 0x4001080C 
RCC_APB2ENR EQU 0x40021018
GPIOA_CRL EQU 0x40010800
	

                AREA    |.text|, CODE, READONLY
                THUMB
                REQUIRE8
                PRESERVE8
                ENTRY
				
				EXPORT  SystemInit          ; 导出SystemInit符号
                EXPORT  main               ; 添加main导出

; SystemInit 函数 - 启动文件需要调用
SystemInit      PROC
                BX      LR                  ; 直接返回，不做任何初始化
                ENDP

; 添加main函数
main            PROC
                BL LED_Init
				
MainLoop        BL LED_ON      ; 点亮LED
                BL Delay       ; 延时
                BL LED_OFF     ; 熄灭LED
                BL Delay       ; 延时
                B MainLoop
                ENDP

Reset_Handler   PROC
                BL LED_Init
                B MainLoop
                ENDP

LED_Init        PROC
                PUSH {R0,R1, LR}
                
                ; 使能GPIOA时钟
                LDR R1,=RCC_APB2ENR
                LDR R0,[R1]
                ORR R0,R0,#0x04  ; 设置第2位（GPIOA使能）
                STR R0,[R1]
                
                ; 配置PA0为推挽输出，50MHz
                LDR R1,=GPIOA_CRL
                LDR R0,[R1]
                BIC R0,R0,#0x0F  ; 清除PA0配置位（bits 0-3）
                ORR R0,R0,#0x03  ; 推挽输出，50MHz
                STR R0,[R1]
                
                ; 初始状态关闭LED（高电平）
                LDR R1,=LED0     ; GPIOA_ODR
                MOV R0,#1        ; PA0高电平
                STR R0,[R1]
             
                POP {R0,R1,PC}
                ENDP

LED_ON          PROC
                PUSH {R0,R1, LR}    
                LDR R1,=LED0     ; GPIOA_ODR
                MOV R0,#0        ; PA0低电平 → LED亮
                STR R0,[R1]
                POP {R0,R1,PC}
                ENDP

LED_OFF         PROC
                PUSH {R0,R1, LR}    
                LDR R1,=LED0     ; GPIOA_ODR
                MOV R0,#1        ; PA0高电平 → LED灭
                STR R0,[R1]
                POP {R0,R1,PC}
                ENDP

Delay           PROC
                PUSH {R0,R1,R2, LR}
                MOV R0,#0
                MOV R1,#0
                MOV R2,#0
DelayLoop0        
                ADD R0,R0,#1
                CMP R0,#100
                BLT DelayLoop0
                MOV R0,#0
                ADD R1,R1,#1
                CMP R1,#100
                BLT DelayLoop0
                MOV R0,#0
                MOV R1,#0
                ADD R2,R2,#1
                CMP R2,#50
                BLT DelayLoop0
                POP {R0,R1,R2,PC}
                ENDP

                END