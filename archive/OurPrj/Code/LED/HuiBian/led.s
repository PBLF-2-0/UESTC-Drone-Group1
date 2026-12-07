                PRESERVE8
                THUMB

                AREA    |.text|, CODE, READONLY
                ENTRY
                EXPORT  SystemInit          ; 导出SystemInit符号
                EXPORT  __main

; SystemInit 函数 - 启动文件需要调用
SystemInit      PROC
                BX      LR                  ; 直接返回，不做任何初始化
                ENDP

__main          PROC
                ; 使能GPIOA时钟
                LDR     R1, =0x40021018
                LDR     R0, [R1]
                ORR     R0, R0, #0x04
                STR     R0, [R1]
                
                ; 配置PA0为输出
                LDR     R1, =0x40010800
                LDR     R0, [R1]
                BIC     R0, R0, #0x0F
                ORR     R0, R0, #0x03
                STR     R0, [R1]
                
                ; 点亮LED
                LDR     R1, =0x4001080C
                LDR     R0, [R1]
                BIC     R0, R0, #0x01
                STR     R0, [R1]
                
                ; 无限循环
loop            B       loop
                ENDP
                
                END