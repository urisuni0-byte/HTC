/*
 * define.h : SVROCB_V1 로드셀 컨트롤 보드 (ATmega8A-AU 16MHz)
 *
 */
//261112
//261117 전원 투입 영점 교정/에러 , 30K 초기 스팬
//261117 LED AUTO 감지 기준 20.0g ON / 18.0g OFF
//261123 에러일때도 무게 송신
//261123 전원 투입 영점 범위 검사 끔 (ZERO_ERR_CHECK 0)
//261123 스테이션 LED 1ST(PD5) <-> 3ST(PD3) 포트 교체
//261127 LED AUTO 감지 기준 7.0g ON / 5.0g OFF (전원 ON 영점 기준 증가량)
//261127 감지(LED)는 300ms 평균으로 빠르게 판단
//261127 센서 이상 아래쪽 기준 50mV 이하 (기존 ADC 5 = 약 24mV)
//261207 센서 이상 LOW(250mV 이하, LED 500ms 점멸) / HIGH(4.97V 이상, LED 1초 점멸) 분리
//261207 센서 이상 LOW 1V 이하 , 전원 ON 후 30초 초기화 (마지막 5초 평균 = 영점) , 초기화 상태 레지스터 18/19
//261207 초기화 동안 스테이션 LED ON , STATE LED 1초 점멸
//261207 하드웨어 변경 : 초기 스팬 41.4mV/g , 과부하 60.0g , 교정 분동 30.0g (최대 60.0g) , 스팬 버전 갱신
//261207 LED AUTO 감지 기준 2.0g 이상 ON / 2.0g 미만 OFF

#ifndef DEFINE_H_
#define DEFINE_H_

#define			FW_VERSION			113		//v1.13

//================================================================
// 포트 (회로도 SVROCB_V1 기준)
//================================================================
// PC0~PC4 (ADC0~4) : L/C_ADC1~5  (INA155 x50 -> MCP6242 x30)
// PC5              : STATE LED D1  (LOW = ON)
// PD0 / PD1        : RS485_RxD / RS485_TxD  (MAX485 RO / DI)
// PD2              : RS485_Drive (MAX485 DE,/RE)  HIGH = 송신
// PD5,PD4,PD3,PD6,PD7 : L/C_1ST ~ L/C_5ST LED (LOW = ON)  * 1ST = PD5 , 3ST = PD3 (교체)
// PB0~PB2          : COM_ID_1~3 (DIP S/W J10, ON = LOW, 외부 10K 풀업)
// SW2 (Tact)       : /RESET 에 연결 -> 누르면 리셋 (전원 투입 영점 다시 실행)

//STATE LED (D1)
#define			LED_ON				(PORTC &= ~(1<<PC5))
#define			LED_OFF				(PORTC |=  (1<<PC5))

//스테이션 LED (D2~D6)
#define			ST1_LED_ON			(PORTD &= ~(1<<PD5))	//261123 1ST <-> 3ST 포트 교체
#define			ST1_LED_OFF			(PORTD |=  (1<<PD5))
#define			ST2_LED_ON			(PORTD &= ~(1<<PD4))
#define			ST2_LED_OFF			(PORTD |=  (1<<PD4))
#define			ST3_LED_ON			(PORTD &= ~(1<<PD3))	//261123 1ST <-> 3ST 포트 교체
#define			ST3_LED_OFF			(PORTD |=  (1<<PD3))
#define			ST4_LED_ON			(PORTD &= ~(1<<PD6))
#define			ST4_LED_OFF			(PORTD |=  (1<<PD6))
#define			ST5_LED_ON			(PORTD &= ~(1<<PD7))
#define			ST5_LED_OFF			(PORTD |=  (1<<PD7))

//RS485 방향
#define			RS485_TX_MODE		(PORTD |=  (1<<PD2))
#define			RS485_RX_MODE		(PORTD &= ~(1<<PD2))

//DIP S/W (ON = 0) -> 0~7
#define			IN_DIP_ID			((~PINB) & 0x07)

//================================================================
// 로드셀 / ADC
//================================================================
#define			CH_NUM				5		//보드당 로드셀 5채널
#define			ADC_AVG_CNT			50		//2ms x 50 = 100ms 동안 합산 (raw = 0~51150)
#define			FILTER_NUM			8		//100ms x 8 = 800ms 이동평균 (송신 무게)
#define			DETECT_FILTER_NUM	3		//100ms x 3 = 300ms 평균 (감지/LED 판단 , 1~FILTER_NUM)

//센서 이상 LOW / HIGH 로 구분
#define			SENSOR_ERR_LOW_MV	1000	//LOW  에러 : ADC 입력 1V 이하 (단선/0V 포화/무부하 전압 부족) -> 스테이션 LED 500ms 점멸
#define			RAW_ERR_LOW			((SENSOR_ERR_LOW_MV*1024UL*ADC_AVG_CNT)/5000UL)	//1V -> raw 10240 (ADC 약 205)
#define			RAW_ERR_HIGH		(1018UL*ADC_AVG_CNT)	//HIGH 에러 : ADC 1018 이상 (약 4.97V , 5V 포화) -> 스테이션 LED 1초 점멸
#define			SENSOR_ERR_TIME		10		//x100ms = 1초 연속이면 에러 판단/해제

//무게 단위 : 0.1g
#define			SPAN_REF_WEIGHT		1000	//스팬은 100.0g 기준 raw 값으로 저장
#define			DEF_SPAN			42370L	//초기 스팬 : 수정 하드웨어 실측 무부하 2.35V , 빈병(15g) 2.95V , 가득(29g) 3.55V -> 41.4mV/g -> 100g = 4.14V = 847 x 50
#define			SPAN_MIN_RAW		250		//스팬 교정 최소 변화량 (ADC 5 x 50)
#define			OVER_WEIGHT			600		//60.0g 이상 -> 과부하 (무부하 2.35V 기준 약 63g 에서 ADC 포화)
#define			WEIGHT_LIMIT		32000	//표시 제한

#define			DEF_DETECT_ON		20		//전원 ON 영점 기준 2.0g 이상 -> 감지 (LED ON)
#define			DEF_DETECT_OFF		20		//2.0g 미만 -> 감지 해제 (히스테리시스 없음)
#define			DETECT_MAX			1000	//설정 범위 0.1~100.0g
#define			DEF_CAL_WEIGHT		300		//스팬 교정 분동 30.0g
#define			CAL_WEIGHT_MIN		100		//10.0g
#define			CAL_WEIGHT_MAX		600		//60.0g (그 이상은 ADC 포화)

//전원 투입 영점 교정 (전원 ON 시 로드셀 무부하로 가정)
// 저장된 영점이 없으면 현재값을 영점으로 EEPROM 저장
// ZERO_ERR_CHECK = 0 (현재) : 범위 제한 없이 전원 ON 마다 현재값을 새 영점으로 EEPROM 저장
// ZERO_ERR_CHECK = 1 : 저장 영점 기준 ±ZERO_ERR_RANGE 이내 -> 현재값을 새 영점으로 EEPROM 저장
// 범위 밖 -> 영점 에러 : 해당 채널 LED 점멸 , 무게는 저장 영점 기준으로 계속 송신 , 저장 영점은 그대로 유지
//          해제 : 무부하로 다시 전원 ON , 또는 메인보드 영점 명령(CMD 1~5, 9)
#define			POWERON_ZERO_TIME	300		//x100ms = 30초 : 전원 ON 후 영점 체크(초기화) 시간
#define			ZERO_AVG_TIME		50		//x100ms = 5초  : 초기화 마지막 5초(25~30초) 평균을 영점으로
#define			ZERO_ERR_CHECK		0		//0 = 범위 검사 안함 (전원 ON 마다 무조건 마지막 5초 평균값을 영점으로) , 1 = 검사 (범위 밖이면 영점 에러)
#define			ZERO_ERR_RANGE		50		//±5.0g (ZERO_ERR_CHECK = 1 일때만 사용)
#define			ZERO_UNSET_L		0x0000	//EEPROM 영점 미설정 값
#define			ZERO_UNSET_H		0xFFFF

#define			LED_MODE_AUTO		0		//무게 감지시 스테이션 LED ON
#define			LED_MODE_MANUAL		1		//메인보드가 LED 직접 제어

//================================================================
// 통신 : 메인보드(마스터) <-> 컨트롤보드(슬레이브)  Modbus RTU
//================================================================
#define			MB_BAUD				9600UL
#define			MB_UBRR				((F_CPU / (8UL * MB_BAUD)) - 1)	//U2X=1 , 9600 -> 207 (0.2%)
#define			MB_FRAME_GAP		5		//ms 수신 없으면 프레임 끝 (3.5문자 = 3.65ms @9600)
#define			MB_TX_DELAY			2		//ms 수신 후 응답 지연 (마스터 방향전환 시간)
#define			MB_ADDR_BASE		1		//슬레이브 주소 = DIP + 1  (DIP 0 -> 1, DIP 1 -> 2 ...)
#define			MB_RX_SIZE			64
#define			MB_TX_SIZE			72
#define			MB_READ_MAX			32		//FC03/04 한번에 읽기 최대 개수
#define			COMM_TIMEOUT		50		//x100ms = 5초 수신 없으면 통신 끊김

#define			MB_EX_FUNC			0x01
#define			MB_EX_ADDR			0x02
#define			MB_EX_VALUE			0x03

//Modbus 레지스터 맵 (FC03/FC04 읽기, FC06/FC16 쓰기)
#define			MB_REG_NUM			40

#define			M_WEIGHT1			0		//0~4  무게 CH1~5 (0.1g, signed)
#define			M_DETECT			5		//bit0~4 감지
#define			M_ERROR				6		//bit0~4 센서 이상 (LOW 또는 HIGH), bit8~12 과부하
#define			M_BOARD_ID			7		//DIP 값 0~7
#define			M_LC_START_NO		8		//CH1 의 로드셀 번호 (DIP0 -> 1, DIP1 -> 6)
#define			M_FW_VERSION		9
#define			M_RAW1				10		//10~14 raw (0~51150)
#define			M_ZERO_ERR			15		//bit0~4 전원 투입 영점 에러
#define			M_ERR_LOW			16		//bit0~4 센서 이상 LOW  (1V 이하)
#define			M_ERR_HIGH			17		//bit0~4 센서 이상 HIGH (4.97V 이상)
#define			M_INIT				18		//1 = 초기화중 (전원 ON 후 30초 영점 체크) , 0 = 완료
#define			M_INIT_REMAIN		19		//초기화 남은 시간 (초)

#define			M_LED_MODE			20		//쓰기 0 = AUTO, 1 = MANUAL
#define			M_LED_MANUAL		21		//쓰기 bit0~4 스테이션 LED (MANUAL)
#define			M_DETECT_ON			22		//쓰기 감지 ON  (0.1g)
#define			M_DETECT_OFF		23		//쓰기 감지 OFF (0.1g)
#define			M_CAL_WEIGHT		24		//쓰기 스팬 교정 분동 무게 (0.1g)
#define			M_CMD				25		//쓰기 명령 (처리 후 0)
#define			M_CMD_RESULT		26		//명령 결과

#define			M_ZERO1				30		//30~34 영점 raw
#define			M_SPAN1				35		//35~39 스팬 raw (100.0g 기준)

#define			M_W_START			M_LED_MODE	//쓰기 가능 영역
#define			M_W_END				M_CMD

//명령 (M_CMD)
#define			CMD_NONE			0
#define			CMD_ZERO1			1		//1~5 CH 영점
#define			CMD_ZERO_ALL		9		//전체 영점
#define			CMD_SPAN1			11		//11~15 CH 스팬 (CAL_WEIGHT 분동 올린 상태)
#define			CMD_SPAN_ALL		19		//전체 스팬
#define			CMD_CAL_INIT		90		//영점/스팬/설정 초기화

#define			CMD_RES_OK			0
#define			CMD_RES_FAIL		1		//센서 이상 또는 변화량 부족
#define			CMD_RES_UNKNOWN		2		//알 수 없는 명령

//================================================================
// EEPROM (ATmega8 : 512 byte)
//================================================================
#define			INIT_DATA			0x5AA5
#define			ADDR_INIT_H			0
#define			ADDR_INIT_L			1
#define			ADDR_ZERO			2		//5 x 2 byte
#define			ADDR_SPAN			12		//5 x 4 byte
#define			ADDR_DETECT_ON		32
#define			ADDR_DETECT_OFF		34
#define			ADDR_CAL_WEIGHT		36
#define			ADDR_LED_MODE		38
#define			ADDR_SET_VER		39		//감지 기준 초기값 버전 (다르면 감지 기준만 새 초기값으로)
#define			SET_VER				3		//1 = 20.0g / 18.0g , 2 = 7.0g / 5.0g , 3 = 2.0g / 2.0g
#define			ADDR_SPAN_VER		40		//초기 스팬 버전 (다르면 스팬만 새 DEF_SPAN 으로 , 하드웨어 변경시 올림)
#define			SPAN_VER			1		//1 = 41.4mV/g 하드웨어

//bSaveFg
#define			SAVE_ZERO			0x01
#define			SAVE_SPAN			0x02
#define			SAVE_SET			0x04

#endif /* DEFINE_H_ */
