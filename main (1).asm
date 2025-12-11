;******************************************************************************
; FINAL PROJECT: EEBOT MAZE RUNNER
;
; Platform:
;   - HCS12 with EEBOT chassis
;
; Summary:
;   - Uses guider sensors to follow a line/path.
;   - Uses bumpers on PORTAD to trigger state changes.
;   - Controls motors via PORTA (direction) and PTT (enable/speed).
;   - Uses ADC for:
;       * Guider sensors (AN1)
;       * Battery voltage (AN0)
;   - Displays battery voltage and current state on the LCD.
;   - Uses Timer Overflow (TOF) interrupt as a simple time base.
;******************************************************************************

        XDEF    Entry, _Startup        ; Export entry symbols
        ABSENTRY Entry                 ; Mark Entry as absolute entry point

        INCLUDE "derivative.inc"       ; Device-specific register definitions

;******************************************************************************
; EQUATES
;******************************************************************************

;-----------------------------
; LCD control constants
;-----------------------------
CLEAR_HOME      EQU   $01              ; Clear display and home cursor
INTERFACE       EQU   $38              ; (From demo) 8-bit, 2-line display (not used here)
CURSOR_OFF      EQU   $0C              ; Display on, cursor off
SHIFT_OFF       EQU   $06              ; Increment address, no shift
LCD_SEC_LINE    EQU   64               ; LCD DDRAM address for start of 2nd line

; LCD I/O mapping (depends on hardware wiring)
LCD_CNTR        EQU   PTJ              ; LCD control: E = PJ7, RS = PJ6
LCD_DAT         EQU   PORTB            ; LCD data: D7..D0
LCD_E           EQU   $80              ; Bit mask for E (PTJ7)
LCD_RS          EQU   $40              ; Bit mask for RS (PTJ6)

; Character constants
NULL            EQU   0                ; String terminator
CR              EQU   $0D              ; Carriage return
SPACE           EQU   ' '              ; Space character

;-----------------------------
; Timing constants
;-----------------------------
; Smaller values = shorter turns.
; Tune T_LEFT / T_RIGHT if it still over/under-steers.
T_LEFT          EQU   2                ; TOF ticks added for left turn
T_RIGHT         EQU   2                ; TOF ticks added for right turn

;-----------------------------
; Robot state constants
;-----------------------------
START           EQU   0
FWD             EQU   1
ALL_STOP        EQU   2
LEFT_TRN        EQU   3
RIGHT_TRN       EQU   4
REV_TRN         EQU   5
LEFT_ALIGN      EQU   6
RIGHT_ALIGN     EQU   7

;******************************************************************************
; RAM VARIABLES
;******************************************************************************

        ORG     $3800

; Baseline guider readings and allowed variances (empirically measured)
BASE_LINE       FCB   $9D
BASE_BOW        FCB   $CA
BASE_MID        FCB   $CA
BASE_PORT       FCB   $CC
BASE_STBD       FCB   $CC

;LINE_VARIANCE       FCB   $18          ; Allowed deviation for line sensor
;BOW_VARIANCE        FCB   $30          ; Allowed deviation for bow sensor
;PORT_VARIANCE       FCB   $20          ; Allowed deviation for port sensor
;MID_VARIANCE        FCB   $20          ; Allowed deviation for mid sensor
;STARBOARD_VARIANCE  FCB   $15          ; Allowed deviation for starboard sensor

LINE_VARIANCE       FCB   $18          ; Allowed deviation for line sensor
BOW_VARIANCE        FCB   $30          ; Allowed deviation for bow sensor
PORT_VARIANCE       FCB   $17          ; Allowed deviation for port sensor
MID_VARIANCE        FCB   $20          ; Allowed deviation for mid sensor
STARBOARD_VARIANCE  FCB   $15          ; Allowed deviation for starboard sensor

; LCD shadow buffers (used to build lines off-screen)
TOP_LINE        RMB   20               ; First line buffer (20 characters)
                FCB   NULL             ; Null terminator

BOT_LINE        RMB   20               ; Second line buffer (20 characters)
                FCB   NULL             ; Null terminator

CLEAR_LINE      FCC   '                    ' ; 20 spaces
                FCB   NULL                 ; Null terminator

TEMP            RMB   1                 ; General-purpose scratch byte

; Guider sensor storage (from read-guider demo)
SENSOR_LINE     FCB   $01               ; Line sensor (initial test value)
SENSOR_BOW      FCB   $23               ; Bow sensor
SENSOR_PORT     FCB   $45               ; Port sensor
SENSOR_MID      FCB   $67               ; Mid sensor
SENSOR_STBD     FCB   $89               ; Starboard sensor
SENSOR_NUM      RMB   1                 ; Index of currently selected sensor (0..4)

; Additional project-specific variables
        ORG     $3850

TOF_COUNTER     DC.B  0                 ; Counts timer overflows (˜ 23 Hz)
CRNT_STATE      DC.B  ALL_STOP          ; Current state (start in ALL_STOP)
T_TURN          DS.B  1                 ; End time (TOF count) for turning

TEN_THOUS       DS.B  1                 ; BCD digit: ten-thousands
THOUSANDS       DS.B  1                 ; BCD digit: thousands
HUNDREDS        DS.B  1                 ; BCD digit: hundreds
TENS            DS.B  1                 ; BCD digit: tens
UNITS           DS.B  1                 ; BCD digit: units
NO_BLANK        DS.B  1                 ; Leading-zero blanking flag

HEX_TABLE       FCC   '0123456789ABCDEF' ; Lookup table for hex digit ? ASCII

BCD_SPARE       RMB   2                 ; Spare bytes (for safety/expansion)

;******************************************************************************
; CODE SECTION
;******************************************************************************

        ORG     $4000

;-----------------------------------
; RESET ENTRY
;-----------------------------------
Entry:
_Startup:

        LDS     #$4000                 ; Initialize stack pointer
        CLI                             ; Enable global interrupts

        JSR     INIT                    ; Configure I/O ports
        JSR     openADC                 ; Initial ADC configuration (compatibility)
        JSR     initLCD                 ; Initialize LCD (4-bit interface)
        JSR     CLR_LCD_BUF             ; Initialize TOP_LINE and BOT_LINE buffers to spaces

        BSET    DDRA,%00000011          ; PORTA[1:0] as outputs (motor direction bits)
        BSET    DDRT,%00110000          ; PTT[5:4] as outputs (motor enable/speed bits)

        JSR     initAD                  ; Final ADC configuration (battery + sensors)
        JSR     initLCD                 ; Ensure LCD properly initialized
        JSR     clrLCD                  ; Clear LCD hardware & home the cursor

        ; Display static labels on LCD
        LDX     #msg1                   ; "Battery volt "
        JSR     putsLCD

        LDAA    #$C0                    ; Move cursor to start of 2nd line
        JSR     cmd2LCD

        LDX     #msg2                   ; "State"
        JSR     putsLCD

        ; Enable timer overflow interrupt (TOF) for timebase
        JSR     ENABLE_TOF

;-----------------------------------
; MAIN CONTROL LOOP
;-----------------------------------
MAIN:
        ; 1) Read guider sensors (with LEDs)
        JSR     G_LEDS_ON               ; Turn guider LEDs on
        JSR     READ_SENSORS            ; Sample all guider sensors into SENSOR_* variables
        JSR     G_LEDS_OFF              ; Turn guider LEDs off

        ; 2) Update LCD with battery voltage and state
        JSR     UPDT_DISPL

        ; 3) Execute current state behaviour
        LDAA    CRNT_STATE
        JSR     DISPATCHER

        BRA     MAIN                    ; Repeat forever

;******************************************************************************
; CONSTANT STRINGS (ROM)
;******************************************************************************

msg1        DC.B  "Battery volt ",0
msg2        DC.B  "State",0

; Table of state name strings (null-terminated, indexed by state * 8)
tab         DC.B  "start  ",0
            DC.B  "fwd    ",0
            DC.B  "all_stp",0
            DC.B  "LeftTurn  ",0
            DC.B  "RightTurn ",0
            DC.B  "RevTrn ",0
            DC.B  "LeftTimed ",0
            DC.B  "RTimed ",0

;******************************************************************************
; DISPATCHER AND STATE HANDLERS
;******************************************************************************

;-----------------------------------
; DISPATCHER
;   Entry:  A = CRNT_STATE
;   Uses chain of VERIFY_* routines.
;-----------------------------------
DISPATCHER:
        JSR     VERIFY_START
        RTS

; Each VERIFY_* compares A to a state and either calls the handler
; or passes control to the next VERIFY_* in the chain.

VERIFY_START:
        CMPA    #START
        BNE     VERIFY_FORWARD
        JSR     START_ST
        RTS

VERIFY_FORWARD:
        CMPA    #FWD
        BNE     VERIFY_STOP
        JSR     FWD_ST
        RTS

VERIFY_STOP:
        CMPA    #ALL_STOP
        BNE     VERIFY_LEFT_TRN
        JSR     ALL_STOP_ST
        RTS

VERIFY_LEFT_TRN:
        CMPA    #LEFT_TRN
        BNE     VERIFY_RIGHT_TRN
        JSR     LEFT
        RTS

VERIFY_RIGHT_TRN:
        CMPA    #RIGHT_TRN
        BNE     VERIFY_REV_TRN
        JSR     RIGHT
        RTS

VERIFY_REV_TRN:
        CMPA    #REV_TRN
        BNE     VERIFY_LEFT_ALIGN
        JSR     REV_TRN_ST
        RTS

VERIFY_LEFT_ALIGN:
        CMPA    #LEFT_ALIGN
        BNE     VERIFY_RIGHT_ALIGN
        JSR     LEFT_ALIGN_DONE
        RTS

VERIFY_RIGHT_ALIGN:
        CMPA    #RIGHT_ALIGN
        BNE     VERIFY_DONE
        JSR     RIGHT_ALIGN_DONE
VERIFY_DONE:
        RTS

;******************************************************************************
; STATE IMPLEMENTATIONS
;******************************************************************************

;-----------------------------------
; START_ST
;   - Robot is waiting to start.
;   - When PORTAD0 bit 2 is set, switch to FWD state.
;-----------------------------------
START_ST:
        BRCLR   PORTAD0,%00000100,ST_RELEASE ; If bit clear ? stay in START
        JSR     INIT_FWD                      ; Begin forward motion
        MOVB    #FWD,CRNT_STATE               ; Next state: FWD
ST_RELEASE:
        RTS

;-----------------------------------
; FWD_ST
;   Forward motion state:
;   - If bow bumper hit: go to REV_TRN (reverse, then turn).
;   - Else if same bit read again: go to ALL_STOP.
;   - Else use guider sensors to:
;       * Maintain alignment on line.
;       * Trigger partial left/right turns or full align states.
;-----------------------------------
FWD_ST:
        ; Check front bumper (bow)
        BRSET   PORTAD0,$04,NO_FWD_BUMP  ; If bit set? (bumper hit)
        MOVB    #REV_TRN,CRNT_STATE      ; Enter REV_TRN state
        JSR     UPDT_DISPL               ; Refresh LCD display
        JSR     INIT_REV                 ; Start reverse
        LDY     #6000                    ; Delay (~300 ms)
        JSR     del_50us
        JSR     INIT_RIGHT               ; Then turn right a bit (timed)
        LDY     #6000                    ; (This delay is before main loop checks)
        JSR     del_50us
        LBRA    EXIT                     ; Return from FWD_ST

NO_FWD_BUMP:
        ; Second bumper check (commented as "stern", but uses same bit)
        BRSET   PORTAD0,$04,NO_FWD_REAR_BUMP
        MOVB    #ALL_STOP,CRNT_STATE     ; Go to ALL_STOP
        JSR     INIT_STOP                ; Stop motors
        LBRA    EXIT

NO_FWD_REAR_BUMP:
        ; Check if robot is correctly aligned on the line using sensors.
        ; All checks below use baseline + variance thresholds.

        ; Bow sensor alignment
        LDAA    SENSOR_BOW
        ADDA    BOW_VARIANCE
        CMPA    BASE_BOW
        BPL     NOT_ALIGNED              ; Too bright/dark ? consider misaligned

        ; Mid sensor alignment
        LDAA    SENSOR_MID
        ADDA    MID_VARIANCE
        CMPA    BASE_MID
        BPL     NOT_ALIGNED

        ; Line sensor alignment (upper bound)
        LDAA    SENSOR_LINE
        ADDA    LINE_VARIANCE
        CMPA    BASE_LINE
        BPL     CHECK_RIGHT_ALIGN        ; If above upper bound, check for right align

        ; Line sensor alignment (lower bound)
        LDAA    SENSOR_LINE
        SUBA    LINE_VARIANCE
        CMPA    BASE_LINE
        BMI     CHECK_LEFT_ALIGN         ; If below lower bound, check for left align

        ; If alignment is acceptable, fall through and do nothing special.
        BRA     EXIT

;-----------------------------------
; NOT_ALIGNED
;   Choose corrective turn based on port/bow/starboard sensor values.
;-----------------------------------
NOT_ALIGNED:
        ; Check port sensor – if above threshold, do a partial left turn
        LDAA    SENSOR_PORT
        ADDA    PORT_VARIANCE
        CMPA    BASE_PORT
        BPL     PARTIAL_LEFT_TRN
        BMI     NO_PORT

NO_PORT:
        ; Check bow sensor – if significantly off, exit (no action)
        LDAA    SENSOR_BOW
        ADDA    BOW_VARIANCE
        CMPA    BASE_BOW
        BPL     EXIT
        BMI     NO_BOW

NO_BOW:
        ; Check starboard sensor – if above threshold, do a partial right turn
        LDAA    SENSOR_STBD
        ADDA    STARBOARD_VARIANCE
        CMPA    BASE_STBD
        BPL     PARTIAL_RIGHT_TRN
        BMI     EXIT

;-----------------------------------
; PARTIAL_LEFT_TRN
;   - Start a short, timed left turn and switch to LEFT_TRN.
;   - No extra long blocking delays here; timing is via T_TURN.
;-----------------------------------
PARTIAL_LEFT_TRN:
        JSR     INIT_LEFT               ; Sets direction + T_TURN
        MOVB    #LEFT_TRN,CRNT_STATE    ; Next loop: LEFT will monitor T_TURN
        RTS

;-----------------------------------
; CHECK_LEFT_ALIGN
;   Enter LEFT_ALIGN state for alignment correction
;   (Here we simply start a left turn and mark LEFT_ALIGN).
;-----------------------------------
CHECK_LEFT_ALIGN:
        JSR     INIT_LEFT               ; Begin left adjust
        MOVB    #LEFT_ALIGN,CRNT_STATE  ; Enter LEFT_ALIGN state
        BRA     EXIT

;-----------------------------------
; PARTIAL_RIGHT_TRN
;   - Start a short, timed right turn and switch to RIGHT_TRN.
;-----------------------------------
PARTIAL_RIGHT_TRN:
        JSR     INIT_RIGHT              ; Sets direction + T_TURN
        MOVB    #RIGHT_TRN,CRNT_STATE   ; Next loop: RIGHT will monitor T_TURN
        RTS

;-----------------------------------
; CHECK_RIGHT_ALIGN
;   Enter RIGHT_ALIGN state for alignment correction.
;-----------------------------------
CHECK_RIGHT_ALIGN:
        JSR     INIT_RIGHT              ; Begin right adjust
        MOVB    #RIGHT_ALIGN,CRNT_STATE ; Enter RIGHT_ALIGN state
        BRA     EXIT

;-----------------------------------
; Shared EXIT label for state routines
;-----------------------------------
EXIT:
        RTS

;-----------------------------------
; LEFT (LEFT_TRN state)
;   - Turn left until TOF_COUNTER reaches T_TURN.
;   - Then go back to FWD.
;-----------------------------------
LEFT:
        LDAA    TOF_COUNTER
        CMPA    T_TURN
        BHS     LEFT_ALIGN_DONE         ; If time reached/passed, finish turn
        RTS                             ; Otherwise keep turning left

LEFT_ALIGN_DONE:
        MOVB    #FWD,CRNT_STATE         ; Go back to forward state
        JSR     INIT_FWD                ; Set motors for forward
        RTS

;-----------------------------------
; RIGHT (RIGHT_TRN state)
;   - Turn right until TOF_COUNTER reaches T_TURN.
;   - Then go back to FWD.
;-----------------------------------
RIGHT:
        LDAA    TOF_COUNTER
        CMPA    T_TURN
        BHS     RIGHT_ALIGN_DONE        ; If time reached/passed, finish turn
        RTS                             ; Otherwise keep turning right

RIGHT_ALIGN_DONE:
        MOVB    #FWD,CRNT_STATE
        JSR     INIT_FWD
        RTS

;-----------------------------------
; REV_TRN_ST (REV_TRN state)
;   - Reverse while monitoring bow sensor.
;   - When in desired range, switch to a left turn, then resume FWD.
;-----------------------------------
REV_TRN_ST:
        LDAA    SENSOR_BOW
        ADDA    BOW_VARIANCE
        CMPA    BASE_BOW
        BMI     EXIT                    ; If still too far, keep reversing

        ; Ready to stop reversing and begin a left turn, then go forward
        JSR     INIT_LEFT
        MOVB    #FWD,CRNT_STATE
        JSR     INIT_FWD
        BRA     EXIT

;-----------------------------------
; ALL_STOP_ST (ALL_STOP state)
;   - Robot stopped. Wait for bumper input to restart.
;   - If PORTAD0 bit 2 set ? go to START.
;-----------------------------------
ALL_STOP_ST:
        BRSET   PORTAD0,%00000100,NO_START_BUMP
        MOVB    #START,CRNT_STATE       ; If condition met, go back to START
NO_START_BUMP:
        RTS

;******************************************************************************
; MOTOR / MOTION INITIALIZATION ROUTINES
;******************************************************************************

;-----------------------------------
; INIT_RIGHT
;   - Start a right turn.
;   - Sets direction bits and enables motors.
;   - Sets T_TURN = TOF_COUNTER + T_RIGHT.
;-----------------------------------
INIT_RIGHT:
        BSET    PORTA,%00000010         ; Starboard forward, port reverse ? right turn
        BCLR    PORTA,%00000001
        BSET    PTT,%00110000           ; Make sure motors are enabled
        LDAA    TOF_COUNTER             ; Current TOF count
        ADDA    #T_RIGHT                ; End time for this turn
        STAA    T_TURN
        RTS

;-----------------------------------
; INIT_LEFT
;   - Start a left turn.
;   - Sets direction bits and enables motors.
;   - Sets T_TURN = TOF_COUNTER + T_LEFT.
;-----------------------------------
INIT_LEFT:
        BSET    PORTA,%00000001         ; Port forward, starboard reverse ? left turn
        BCLR    PORTA,%00000010
        BSET    PTT,%00110000           ; Make sure motors are enabled
        LDAA    TOF_COUNTER             ; Current TOF count
        ADDA    #T_LEFT                 ; End time for this turn
        STAA    T_TURN
        RTS

;-----------------------------------
; INIT_FWD
;   - Set both motors to forward direction and enable drive.
;-----------------------------------
INIT_FWD:
        BCLR    PORTA,%00000011         ; Both direction bits = 0 ? forward
        BSET    PTT,%00110000           ; Enable both drive motors
        RTS

;-----------------------------------
; INIT_REV
;   - Set both motors to reverse direction and enable drive.
;-----------------------------------
INIT_REV:
        BSET    PORTA,%00000011         ; Both direction bits = 1 ? reverse
        BSET    PTT,%00110000           ; Enable both drive motors
        RTS

;-----------------------------------
; INIT_STOP
;   - Disable both drive motors.
;-----------------------------------
INIT_STOP:
        BCLR    PTT,%00110000           ; Turn off drive motors
        RTS

;******************************************************************************
; BASIC PORT / ADC INITIALIZATION
;******************************************************************************

;-----------------------------------
; INIT
;   - Configure ports for sensors and LCD.
;-----------------------------------
INIT:
        BCLR    DDRAD,$FF                ; PORTAD as input (for bumpers/sensors)
        BSET    DDRA,$FF                 ; PORTA as output (motors, sensor select)
        BSET    DDRB,$FF                 ; PORTB as output (LCD data)
        BSET    DDRJ,$C0                 ; PTJ6, PTJ7 as outputs (LCD control)
        RTS

;-----------------------------------
; openADC
;   - Basic ADC enable (from read-guider demo).
;-----------------------------------
openADC:
        MOVB    #$80,ATDCTL2             ; Power up ADC
        LDY     #1                       ; Wait ~50 µs
        JSR     del_50us
        MOVB    #$20,ATDCTL3             ; 4 conversions, channel AN1
        MOVB    #$97,ATDCTL4             ; 8-bit resolution, prescaler settings
        RTS

;******************************************************************************
; LCD BUFFER UTILITIES
;******************************************************************************

;-----------------------------------
; CLR_LCD_BUF
;   - Fill TOP_LINE and BOT_LINE with spaces.
;-----------------------------------
CLR_LCD_BUF:
        LDX     #CLEAR_LINE
        LDY     #TOP_LINE
        JSR     STRCPY

CLB_SECOND:
        LDX     #CLEAR_LINE
        LDY     #BOT_LINE
        JSR     STRCPY

CLB_EXIT:
        RTS

;-----------------------------------
; STRCPY
;   - Copy null-terminated string from [X] to [Y].
;   - Copies including the terminating NULL.
;-----------------------------------
STRCPY:
        PSHX                            ; Save registers used
        PSHY
        PSHA

STRCPY_LOOP:
        LDAA    0,X                     ; Get source character
        STAA    0,Y                     ; Store to destination
        BEQ     STRCPY_EXIT             ; Stop on NULL
        INX
        INY
        BRA     STRCPY_LOOP

STRCPY_EXIT:
        PULA
        PULY
        PULX
        RTS

;******************************************************************************
; GUIDER LED CONTROL
;******************************************************************************

;-----------------------------------
; G_LEDS_ON
;   - Enable guider sensor LEDs (PORTA bit 5).
;-----------------------------------
G_LEDS_ON:
        BSET    PORTA,%00100000
        RTS

;-----------------------------------
; G_LEDS_OFF
;   - Disable guider sensor LEDs (PORTA bit 5).
;-----------------------------------
G_LEDS_OFF:
        BCLR    PORTA,%00100000
        RTS

;******************************************************************************
; GUIDER SENSOR READING
;******************************************************************************

;-----------------------------------
; READ_SENSORS
;   - Read all guider sensors using ADC channel AN1.
;   - Stores results into SENSOR_LINE, SENSOR_BOW, SENSOR_PORT,
;     SENSOR_MID, SENSOR_STBD in sequence.
;-----------------------------------
READ_SENSORS:
        CLR     SENSOR_NUM              ; Start with sensor index 0
        LDX     #SENSOR_LINE            ; X points to first sensor byte

RS_MAIN_LOOP:
        LDAA    SENSOR_NUM              ; Sensor index 0..4
        JSR     SELECT_SENSOR           ; Update hardware selection

        LDY     #100                    ; Wait ~5 ms for sensor to stabilize
        JSR     del_50us

        LDAA    #%10000001              ; Start ADC conversion on AN1
        STAA    ATDCTL5

        BRCLR   ATDSTAT0,$80,*          ; Wait until conversion sequence complete

        LDAA    ATDDR0L                 ; Get ADC result (8-bit)
        STAA    0,X                     ; Store at current sensor location

        CPX     #SENSOR_STBD            ; Last sensor?
        BEQ     RS_EXIT                 ; If yes, exit

        INC     SENSOR_NUM              ; Next sensor index
        INX                              ; Move to next RAM location
        BRA     RS_MAIN_LOOP

RS_EXIT:
        RTS

;-----------------------------------
; SELECT_SENSOR
;   - Selects one of the guider sensors via PORTA bits 2..4.
;   Entry: A = sensor number 0..4
;   Effect: PORTA bits 2..4 updated, others preserved.
;-----------------------------------
SELECT_SENSOR:
        PSHA                            ; Save sensor index

        LDAA    PORTA                   ; Read current PORTA value
        ANDA    #%11100011              ; Clear bits 2..4 (sensor select)
        STAA    TEMP                    ; Keep other bits unchanged

        PULA                            ; Restore sensor index
        ASLA                            ; Shift into bits 2..4
        ASLA
        ANDA    #%00011100              ; Mask to bits 2..4 only

        ORAA    TEMP                    ; Merge with preserved bits
        STAA    PORTA                   ; Update hardware
        RTS

;******************************************************************************
; SENSOR DISPLAY (HEX VALUES) – UNUSED IN MAIN, BUT KEPT
;******************************************************************************

DP_FRONT_SENSOR  EQU   TOP_LINE+3
DP_PORT_SENSOR   EQU   BOT_LINE+0
DP_MID_SENSOR    EQU   BOT_LINE+3
DP_STBD_SENSOR   EQU   BOT_LINE+6
DP_LINE_SENSOR   EQU   BOT_LINE+9

;-----------------------------------
; DISPLAY_SENSORS
;   - Converts sensor readings to 2-digit hex and stores them into
;     TOP_LINE / BOT_LINE, then writes buffers to LCD.
;   - Not called from MAIN in this project, but available for debugging.
;-----------------------------------
DISPLAY_SENSORS:
        ; Bow (front) sensor
        LDAA    SENSOR_BOW
        JSR     BIN2ASC                 ; Hex ? ASCII in D (A = MS, B = LS)
        LDX     #DP_FRONT_SENSOR
        STD     0,X

        ; Port sensor
        LDAA    SENSOR_PORT
        JSR     BIN2ASC
        LDX     #DP_PORT_SENSOR
        STD     0,X

        ; Mid sensor
        LDAA    SENSOR_MID
        JSR     BIN2ASC
        LDX     #DP_MID_SENSOR
        STD     0,X

        ; Starboard sensor
        LDAA    SENSOR_STBD
        JSR     BIN2ASC
        LDX     #DP_STBD_SENSOR
        STD     0,X

        ; Line sensor
        LDAA    SENSOR_LINE
        JSR     BIN2ASC
        LDX     #DP_LINE_SENSOR
        STD     0,X

        ; Copy shadow buffers to LCD
        LDAA    #CLEAR_HOME             ; Clear display and home cursor
        JSR     cmd2LCD

        LDY     #40                     ; Wait ˜ 2 ms for clear completion
        JSR     del_50us

        LDX     #TOP_LINE               ; Write first line
        JSR     putsLCD

        LDAA    #LCD_SEC_LINE           ; Move to second line
        JSR     LCD_POS_CRSR

        LDX     #BOT_LINE               ; Write second line
        JSR     putsLCD

        RTS

;******************************************************************************
; BATTERY VOLTAGE + STATE DISPLAY
;******************************************************************************

;-----------------------------------
; UPDT_DISPL
;   - Reads battery voltage from ADC channel 0.
;   - Scales and converts to BCD and ASCII.
;   - Updates LCD:
;       * First line: numeric battery voltage (XXXX.X format).
;       * Second line: state name (from tab table).
;-----------------------------------
UPDT_DISPL:
        MOVB    #$90,ATDCTL5            ; Right-justified, unsigned, single conv, ch=0, start
        BRCLR   ATDSTAT0,$80,*          ; Wait until conversion complete

        LDAA    ATDDR0L                 ; Raw ADC result (channel 0)
        LDAB    #39                     ; Scale factor
        MUL                              ; D = result * 39
        ADDD    #600                    ; Offset: D = D + 600
        JSR     int2BCD                 ; Convert integer in D to BCD digits
        JSR     BCD2ASC                 ; Convert BCD digits to ASCII with leading blanks

        ; Write voltage (5 chars) at end of first line: XXXX.X
        LDAA    #$8D                    ; Cursor addr: end of "Battery volt "
        JSR     cmd2LCD

        LDAA    TEN_THOUS               ; 10,000s digit (ASCII or blank)
        JSR     putcLCD
        LDAA    THOUSANDS               ; 1,000s digit
        JSR     putcLCD
        LDAA    #'.'                    ; Decimal point
        JSR     putcLCD
        LDAA    HUNDREDS                ; Hundreds digit
        JSR     putcLCD

        ; Write state name at end of second line
        LDAA    #$C7                    ; Cursor addr: after "State"
        JSR     cmd2LCD

        LDAB    CRNT_STATE              ; State index
        LSLB                            ; Multiply by 8 (each entry is 8 bytes)
        LSLB
        LSLB
        LDX     #tab                    ; Base of state strings
        ABX                             ; X = address of selected state string
        JSR     putsLCD                 ; Print state name
        RTS

;******************************************************************************
; TIMER OVERFLOW (TOF) SUPPORT
;******************************************************************************

;-----------------------------------
; ENABLE_TOF
;   - Enable free-running timer counter and TOF interrupt.
;-----------------------------------
ENABLE_TOF:
        LDAA    #%10000000
        STAA    TSCR1                   ; Enable TCNT
        STAA    TFLG2                   ; Clear TOF flag
        LDAA    #%10000100              ; Enable TOI, prescaler = 16
        STAA    TSCR2
        RTS

;-----------------------------------
; TOF_ISR
;   - Timer overflow interrupt service routine.
;   - Increments TOF_COUNTER and clears TOF flag.
;-----------------------------------
TOF_ISR:
        INC     TOF_COUNTER
        LDAA    #%10000000              ; Clear TOF flag
        STAA    TFLG2
        RTI

;******************************************************************************
; LCD & DELAY UTILITY ROUTINES
;******************************************************************************

;-----------------------------------
; initLCD
;   - Initializes the LCD in 4-bit mode.
;   - Uses dataMov to send commands.
;-----------------------------------
initLCD:
        BSET    DDRB,%11111111          ; PORTB as output (LCD data)
        BSET    DDRJ,%11000000          ; PTJ6,7 as outputs (LCD control)

        LDY     #2000                   ; Wait ~100 ms for LCD power-up
        JSR     del_50us

        LDAA    #$28                    ; 4-bit, 2-line, 5x8 font
        JSR     cmd2LCD
        LDAA    #$0C                    ; Display on, cursor off
        JSR     cmd2LCD
        LDAA    #$06                    ; Entry mode: increment, no shift
        JSR     cmd2LCD
        RTS

;-----------------------------------
; clrLCD
;   - Clears LCD and waits for operation to complete.
;-----------------------------------
clrLCD:
        LDAA    #CLEAR_HOME
        JSR     cmd2LCD
        LDY     #40                     ; Wait ~2 ms
        JSR     del_50us
        RTS

;-----------------------------------
; del_50us
;   - Nested delay loops.
;   - Y = outer loop count (each iteration ˜ 50 µs).
;-----------------------------------
del_50us:
        PSHX                            ; Save X
eloop:
        LDX     #300                    ; Inner loop count
iloop:
        NOP
        DBNE    X,iloop                 ; Decrement X, loop until zero
        DBNE    Y,eloop                 ; Decrement Y, loop outer
        PULX                            ; Restore X
        RTS

;-----------------------------------
; cmd2LCD
;   - Send command byte in A to LCD instruction register.
;-----------------------------------
cmd2LCD:
        BCLR    LCD_CNTR,LCD_RS         ; RS = 0 ? instruction register
        JSR     dataMov                 ; Send byte (upper then lower nibble)
        RTS

;-----------------------------------
; putsLCD
;   - Print null-terminated string at [X] to LCD.
;-----------------------------------
putsLCD:
        LDAA    1,X+                    ; Get character, post-increment X
        BEQ     donePS                  ; Stop on NULL
        JSR     putcLCD
        BRA     putsLCD
donePS:
        RTS

;-----------------------------------
; putcLCD
;   - Send character in A to LCD data register.
;-----------------------------------
putcLCD:
        BSET    LCD_CNTR,LCD_RS         ; RS = 1 ? data register
        JSR     dataMov
        RTS

;-----------------------------------
; dataMov
;   - Low-level 4-bit write to LCD.
;   - Assumes command/data already in A.
;   - Sends upper nibble, then lower nibble, with E strobes.
;-----------------------------------
dataMov:
        BSET    LCD_CNTR,LCD_E          ; E high
        STAA    LCD_DAT                 ; Put byte (upper nibble used)
        BCLR    LCD_CNTR,LCD_E          ; E low, latch upper nibble

        LSLA                            ; Shift lower nibble into upper bits
        LSLA
        LSLA
        LSLA

        BSET    LCD_CNTR,LCD_E          ; E high
        STAA    LCD_DAT                 ; Put shifted byte (lower nibble)
        BCLR    LCD_CNTR,LCD_E          ; E low, latch lower nibble

        LDY     #1                      ; Short delay for LCD
        JSR     del_50us
        RTS

;******************************************************************************
; ADC CONFIGURATION FOR BATTERY + GENERAL USE
;******************************************************************************

;-----------------------------------
; initAD
;   - ADC configuration used by this project.
;   - Called after openADC to override default settings.
;-----------------------------------
initAD:
        MOVB    #$C0,ATDCTL2            ; Power up ADC, fast flag clear
        JSR     del_50us                ; Wait for ADC to stabilize
        MOVB    #$00,ATDCTL3            ; 8 conversions per sequence
        MOVB    #$85,ATDCTL4            ; 8-bit resolution, prescaler settings
        BSET    ATDDIEN,$0C             ; AN3, AN2 as digital inputs
        RTS

;******************************************************************************
; INTEGER/BINARY TO BCD/ASCII CONVERSION
;******************************************************************************

;-----------------------------------
; int2BCD
;   - Convert 16-bit integer in D to BCD digits.
;   - Stores result in TEN_THOUS, THOUSANDS, HUNDREDS, TENS, UNITS.
;-----------------------------------
int2BCD:
        XGDX                            ; D ? X (keep copy)
        LDAA    #0                      ; Clear BCD buffer
        STAA    TEN_THOUS
        STAA    THOUSANDS
        STAA    HUNDREDS
        STAA    TENS
        STAA    UNITS
        STAA    BCD_SPARE
        STAA    BCD_SPARE+1

        CPX     #0                      ; Zero input?
        BEQ     CON_EXIT                ; If so, we're done (all digits zero)

        XGDX                            ; Restore D as dividend
        LDX     #10                     ; Divisor 10
        IDIV                            ; D / X ? quotient in X, remainder in D
        STAB    UNITS                   ; Units digit

        CPX     #0
        BEQ     CON_EXIT

        XGDX                            ; Quotient ? D
        LDX     #10
        IDIV
        STAB    TENS

        CPX     #0
        BEQ     CON_EXIT

        XGDX
        LDX     #10
        IDIV
        STAB    HUNDREDS

        CPX     #0
        BEQ     CON_EXIT

        XGDX
        LDX     #10
        IDIV
        STAB    THOUSANDS

        CPX     #0
        BEQ     CON_EXIT

        XGDX
        LDX     #10
        IDIV
        STAB    TEN_THOUS

CON_EXIT:
        RTS

;-----------------------------------
; LCD_POS_CRSR
;   - Position LCD cursor to DDRAM address in A (0..79).
;-----------------------------------
LCD_POS_CRSR:
        ORAA    #%10000000              ; Set high bit (command format)
        JSR     cmd2LCD
        RTS

;-----------------------------------
; BIN2ASC
;   - Convert 8-bit binary in A to two ASCII hex chars in D.
;   - Returns: D = [MS digit in A, LS digit in B].
;-----------------------------------
BIN2ASC:
        PSHA                            ; Save original value
        TAB                             ; Copy to B
        ANDB    #%00001111              ; Low nibble only
        CLRA
        ADDD    #HEX_TABLE              ; Address low nibble char
        XGDX
        LDAA    0,X                     ; A = LS hex digit

        PULB                            ; B = original value
        PSHA                            ; Save LS digit on stack
        RORB                            ; Rotate upper nibble into low nibble
        RORB
        RORB
        RORB
        ANDB    #%00001111              ; Mask to 0..15
        CLRA
        ADDD    #HEX_TABLE              ; Address MS nibble char
        XGDX
        LDAA    0,X                     ; A = MS hex digit
        PULB                            ; B = LS hex digit
        RTS

;-----------------------------------
; BCD2ASC
;   - Convert BCD digits to ASCII characters.
;   - Leading zeros are replaced by spaces, except for UNITS.
;   - Modifies TEN_THOUS, THOUSANDS, HUNDREDS, TENS, UNITS in-place.
;-----------------------------------
BCD2ASC:
        LDAA    #0
        STAA    NO_BLANK                ; 0 ? no non-zero digit seen yet

C_TTHOU:
        LDAA    TEN_THOUS               ; Ten-thousands digit
        ORAA    NO_BLANK
        BNE     NOT_BLANK1

ISBLANK1:
        LDAA    #' '                    ; Replace with space
        STAA    TEN_THOUS
        BRA     C_THOU

NOT_BLANK1:
        LDAA    TEN_THOUS               ; Convert to ASCII
        ORAA    #$30
        STAA    TEN_THOUS
        LDAA    #1
        STAA    NO_BLANK

C_THOU:
        LDAA    THOUSANDS
        ORAA    NO_BLANK
        BNE     NOT_BLANK2

ISBLANK2:
        LDAA    #' '
        STAA    THOUSANDS
        BRA     C_HUNS

NOT_BLANK2:
        LDAA    THOUSANDS
        ORAA    #$30
        STAA    THOUSANDS
        LDAA    #1
        STAA    NO_BLANK

C_HUNS:
        LDAA    HUNDREDS
        ORAA    NO_BLANK
        BNE     NOT_BLANK3

ISBLANK3:
        LDAA    #' '
        STAA    HUNDREDS
        BRA     C_TENS

NOT_BLANK3:
        LDAA    HUNDREDS
        ORAA    #$30
        STAA    HUNDREDS
        LDAA    #1
        STAA    NO_BLANK

C_TENS:
        LDAA    TENS
        ORAA    NO_BLANK
        BNE     NOT_BLANK4

ISBLANK4:
        LDAA    #' '
        STAA    TENS
        BRA     C_UNITS

NOT_BLANK4:
        LDAA    TENS
        ORAA    #$30
        STAA    TENS

C_UNITS:
        LDAA    UNITS                   ; Units are never blanked
        ORAA    #$30
        STAA    UNITS
        RTS

;******************************************************************************
; INTERRUPT VECTORS
;******************************************************************************

        ORG     $FFDE                   ; Timer Overflow vector
        DC.W    TOF_ISR

        ORG     $FFFE                   ; Reset vector
        DC.W    Entry
