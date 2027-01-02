
// ---------------- 모터 핀 ----------------
// 바퀴 배치 (위에서 본 그림, 위쪽이 로봇 앞)
// PWMA: 속도     DIRA1,DIRA2: 바퀴뱡향 설정하는 핀
//    A(왼쪽 앞) ---- B(오른쪽 앞)
//    C(왼쪽 뒤) ---- D(오른쪽 뒤)
#define PWMA 12    // A 모터 속도 (PWM)
#define DIRA1 34
#define DIRA2 35   // A 모터 방향

#define PWMB 8     // B 모터 속도 (PWM)
#define DIRB1 37
#define DIRB2 36   // B 모터 방향

#define PWMC 9     // C 모터 속도 (PWM)
#define DIRC1 43
#define DIRC2 42   // C 모터 방향

#define PWMD 5     // D 모터 속도 (PWM)
#define DIRD1 A4   // 예전 보드는 26
#define DIRD2 A5   // 예전 보드는 27 — D 모터 방향


// ---------------- 모터 한 개씩 움직이는 매크로 ----------------
// do{ ... }while(0) : 여러 문장을 "한 문장"처럼 쓰게 해 주는 관용구
//   FORWARD(pwm) : 모터별 방향 핀 설정 → 앞으로, 속도 pwm(0~255)
//   BACKOFF(pwm) : DIR1=HIGH, DIR2=LOW  → 뒤로
//   STOP(x)      : DIR 둘 다 LOW, PWM 0 → 정지 (x는 쓰지 않음, 모양만 맞춤)
#define MOTORA_FORWARD(pwm)    do{digitalWrite(DIRA1,HIGH); digitalWrite(DIRA2,LOW);analogWrite(PWMA,pwm);}while(0)
#define MOTORA_BACKOFF(pwm)    do{digitalWrite(DIRA1,LOW);digitalWrite(DIRA2,HIGH); analogWrite(PWMA,pwm);}while(0)
#define MOTORA_STOP(x)         do{digitalWrite(DIRA1,LOW); digitalWrite(DIRA2,LOW); analogWrite(PWMA,0);}while(0)

#define MOTORB_FORWARD(pwm)    do{digitalWrite(DIRB1,LOW); digitalWrite(DIRB2,HIGH);analogWrite(PWMB,pwm);}while(0)
#define MOTORB_BACKOFF(pwm)    do{digitalWrite(DIRB1,HIGH);digitalWrite(DIRB2,LOW); analogWrite(PWMB,pwm);}while(0)
#define MOTORB_STOP(x)         do{digitalWrite(DIRB1,LOW); digitalWrite(DIRB2,LOW); analogWrite(PWMB,0);}while(0)

#define MOTORC_FORWARD(pwm)    do{digitalWrite(DIRC1,HIGH); digitalWrite(DIRC2,LOW);analogWrite(PWMC,pwm);}while(0)
#define MOTORC_BACKOFF(pwm)    do{digitalWrite(DIRC1,LOW);digitalWrite(DIRC2,HIGH); analogWrite(PWMC,pwm);}while(0)
#define MOTORC_STOP(x)         do{digitalWrite(DIRC1,LOW); digitalWrite(DIRC2,LOW); analogWrite(PWMC,0);}while(0)

#define MOTORD_FORWARD(pwm)    do{digitalWrite(DIRD1,LOW); digitalWrite(DIRD2,HIGH);analogWrite(PWMD,pwm);}while(0)
#define MOTORD_BACKOFF(pwm)    do{digitalWrite(DIRD1,HIGH);digitalWrite(DIRD2,LOW); analogWrite(PWMD,pwm);}while(0)
#define MOTORD_STOP(x)         do{digitalWrite(DIRD1,LOW); digitalWrite(DIRD2,LOW); analogWrite(PWMD,0);}while(0)

// ---------------- 시리얼 · 로그 ----------------
// Serial  : Jetson USB 직접 연결
// Serial2 : COM2 USB-TTL
// Serial3 : COM3 HC-05 블루투스

#define LOG_DEBUG          // 이 줄을 지우면(주석 처리) 메시지를 보내지 않음

#ifdef LOG_DEBUG
#define M_LOG Serial3.print
#else
#define M_LOG
#endif

// ---------------- 속도 ----------------
#define SPEED_PWM1 50
#define SPEED_PWM2 100
#define SPEED_PWM3 150
#define SPEED_PWM4 200
#define SPEED_PWM5 250

// 통신 속도
const unsigned long SERIAL_BAUD = 9600;

int turnLevel = 4;  // 0~12, default ratio 0.5
int speedLevel = 1;

//const float W = 20.0, L = 25.0; // cm: measure actual chassis
//const float K = (W + L) / 2.0;

int Motor_PWM = SPEED_PWM1;  // 지금 속도 (0~255)

char preCmd = 'H';
char curCmd = 'H';
const unsigned long DRIVE_TIMEOUT_MS = 1000;
unsigned long lastSerialMotion = 0;
HardwareSerial *drivePort = nullptr;  // USB Serial, Jetson Serial2 또는 HC-05 Serial3


// ---------------- 로봇 전체 움직임 ----------------
// 그림의 ↑ = 바퀴 앞으로, ↓ = 뒤로, = = 정지

//    ↑A-----B↑
//     |  ↑  |
//     |  |  |
//    ↑C-----D↑
void ADVANCE()   // 전진
{
  MOTORA_FORWARD(Motor_PWM); MOTORB_FORWARD(Motor_PWM);
  MOTORC_FORWARD(Motor_PWM); MOTORD_FORWARD(Motor_PWM);
}

//    ↓A-----B↓
//     |  |  |
//     |  ↓  |
//    ↓C-----D↓
void BACK()      // 후진
{
  MOTORA_BACKOFF(Motor_PWM); MOTORB_BACKOFF(Motor_PWM);
  MOTORC_BACKOFF(Motor_PWM); MOTORD_BACKOFF(Motor_PWM);
}

//    =A-----B↑
//     |   ↖ |
//     | ↖   |
//    ↑C-----D=
void LEFT_1()    // 왼쪽 위 대각선
{
  MOTORA_STOP(Motor_PWM);    MOTORB_FORWARD(Motor_PWM);
  MOTORC_FORWARD(Motor_PWM); MOTORD_STOP(Motor_PWM);
}

//    ↓A-----B↑
//     |  ←  |
//     |  ←  |
//    ↑C-----D↓
void LEFT_2()    // 왼쪽 옆으로
{
  MOTORA_BACKOFF(Motor_PWM); MOTORB_FORWARD(Motor_PWM);
  MOTORC_FORWARD(Motor_PWM); MOTORD_BACKOFF(Motor_PWM);
}

//    ↓A-----B=
//     | ↙   |
//     |   ↙ |
//    =C-----D↓
void LEFT_3()    // 왼쪽 아래 대각선
{
  MOTORA_BACKOFF(Motor_PWM); MOTORB_STOP(Motor_PWM);
  MOTORC_STOP(Motor_PWM);    MOTORD_BACKOFF(Motor_PWM);
}

//    ↑A-----B=
//     | ↗   |
//     |   ↗ |
//    =C-----D↑
void RIGHT_1()   // 오른쪽 위 대각선
{
  MOTORA_FORWARD(Motor_PWM); MOTORB_STOP(Motor_PWM);
  MOTORC_STOP(Motor_PWM);    MOTORD_FORWARD(Motor_PWM);
}

//    ↑A-----B↓
//     |  →  |
//     |  →  |
//    ↓C-----D↑
void RIGHT_2()   // 오른쪽 옆으로
{
  MOTORA_FORWARD(Motor_PWM); MOTORB_BACKOFF(Motor_PWM);
  MOTORC_BACKOFF(Motor_PWM); MOTORD_FORWARD(Motor_PWM);
}

//    =A-----B↓
//     |   ↘ |
//     | ↘   |
//    ↓C-----D=
void RIGHT_3()   // 오른쪽 아래 대각선
{
  MOTORA_STOP(Motor_PWM);    MOTORB_BACKOFF(Motor_PWM);
  MOTORC_BACKOFF(Motor_PWM); MOTORD_STOP(Motor_PWM);
}

//    =A-----B↑
//     |  ↺  |
//    =C-----D↑
// 안쪽 바퀴 두 개의 출력을 끄고 바깥쪽 바퀴만 전진시킨다.
void PIVOT_LEFT() {
  MOTORA_STOP(Motor_PWM); MOTORB_FORWARD(Motor_PWM);
  MOTORC_STOP(Motor_PWM); MOTORD_FORWARD(Motor_PWM);
}

//    ↑A-----B=
//     |  ↻  |
//    ↑C-----D=
void PIVOT_RIGHT() {
  MOTORA_FORWARD(Motor_PWM); MOTORB_STOP(Motor_PWM);
  MOTORC_FORWARD(Motor_PWM); MOTORD_STOP(Motor_PWM);
}

//    ↓A-----B↑
//     |  ↺  |
//    ↓C-----D↑
void TURN_LEFT()   // 제자리 왼쪽(반시계) 회전 — 추가
{
  MOTORA_BACKOFF(Motor_PWM); MOTORB_FORWARD(Motor_PWM);
  MOTORC_BACKOFF(Motor_PWM); MOTORD_FORWARD(Motor_PWM);
}

//    ↑A-----B↓
//     |  ↻  |
//    ↑C-----D↓
void TURN_RIGHT()  // 제자리 오른쪽(시계) 회전 — 추가
{
  MOTORA_FORWARD(Motor_PWM); MOTORB_BACKOFF(Motor_PWM);
  MOTORC_FORWARD(Motor_PWM); MOTORD_BACKOFF(Motor_PWM);
}

//    =A-----B=
//     |  =  |
//     |  =  |
//    =C-----D=
void STOP()      // 정지
{
  MOTORA_STOP(Motor_PWM); MOTORB_STOP(Motor_PWM);
  MOTORC_STOP(Motor_PWM); MOTORD_STOP(Motor_PWM);
}

// Signed PWM: negative means reverse, never pass negative to analogWrite.
float getTurnRatio(int level) {
  level = constrain(level, 0, 12);
  return level <= 8 ? 1.0f - level / 8.0f : -(level - 8) / 4.0f;
}
void setLeftPWM(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) { MOTORA_FORWARD(pwm); MOTORC_FORWARD(pwm); }
  else if (pwm < 0) { MOTORA_BACKOFF(-pwm); MOTORC_BACKOFF(-pwm); }
  else { MOTORA_STOP(0); MOTORC_STOP(0); }
}
void setRightPWM(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) { MOTORB_FORWARD(pwm); MOTORD_FORWARD(pwm); }
  else if (pwm < 0) { MOTORB_BACKOFF(-pwm); MOTORD_BACKOFF(-pwm); }
  else { MOTORB_STOP(0); MOTORD_STOP(0); }
}
void drive(int speed, int turn) {
  speed = constrain(speed, 0, 5);
  turn = constrain(turn, -12, 12);
  int base = speed * 50;
  int inner = round(base * getTurnRatio(abs(turn)));
  setLeftPWM(turn > 0 ? inner : base);
  setRightPWM(turn < 0 ? inner : base);
}
void ADVANCE_LEFT() { drive(speedLevel, turnLevel); }
void ADVANCE_RIGHT() { drive(speedLevel, -turnLevel); }

// 디버깅용 현재 상태 출력
void printStatus(){
  M_LOG("PWM: "); M_LOG(Motor_PWM); M_LOG("\r\n");
  M_LOG("TURN LEVEL: "); M_LOG(turnLevel); M_LOG("\r\n");
  M_LOG("CMD: "); M_LOG(curCmd); M_LOG("\r\n");
}

void cmdProcess(char Uart_Data) {

  // 줄바꿈 \r \n  무시
  if (Uart_Data == '\r' || Uart_Data == '\n') {
    M_LOG("n\r\n");
    return;
  }

  // 소문자이면 대문자로 변환
  if(Uart_Data >= 'a' && Uart_Data <= 'z') {
    Uart_Data -= 32;
  }

  switch (Uart_Data)
  {
    case 'Y':  ADVANCE();     M_LOG("Run!\r\n");           break;
    case 'U':  RIGHT_1();     M_LOG("Right up!\r\n");      break;
    case 'J':  RIGHT_2();     M_LOG("Right!\r\n");         break;
    case 'N':  RIGHT_3();     M_LOG("Right down!\r\n");    break;
    case 'B':  BACK();        M_LOG("Back!\r\n");          break;
    case 'T':  LEFT_1();      M_LOG("Left up!\r\n");       break;
    case 'G':  LEFT_2();      M_LOG("Left!\r\n");          break;
    case 'V':  LEFT_3();      M_LOG("Left down!\r\n");     break;
    case 'C':  PIVOT_LEFT();  M_LOG("Pivot Left!\r\n");    break;
    case 'D':  PIVOT_RIGHT(); M_LOG("Pivot right!\r\n");   break;
    case 'F':  TURN_LEFT();   M_LOG("Turn left!\r\n");     break;
    case 'K':  TURN_RIGHT();  M_LOG("Turn right!\r\n");    break;
    case 'X':  ADVANCE_RIGHT();  M_LOG("Turn right!\r\n"); break;
    case 'Z':  ADVANCE_LEFT();  M_LOG("Turn left!\r\n");   break;
    case 'H':  STOP();        M_LOG("Stop!\r\n");          break;
    case '1':  speedLevel = 1; Motor_PWM = SPEED_PWM1; M_LOG("PWM1\r\n");  break;
    case '2':  speedLevel = 2; Motor_PWM = SPEED_PWM2; M_LOG("PWM2\r\n");  break;
    case '3':  speedLevel = 3; Motor_PWM = SPEED_PWM3; M_LOG("PWM3\r\n");  break;
    case '4':  speedLevel = 4; Motor_PWM = SPEED_PWM4; M_LOG("PWM4\r\n");  break;
    case '5':  speedLevel = 5; Motor_PWM = SPEED_PWM5; M_LOG("PWM5\r\n");  break;
    case 'P':  printStatus();  break;
    default : break;
  }
}

// ---------------- 시리얼로 받은 글자 처리 ----------------
void UART_Control(HardwareSerial &port)
{
  static HardwareSerial *lanePort = nullptr;
  static HardwareSerial *settingPort = nullptr;
  static int digits = 0, value = 0;
  static unsigned long settingTime = 0;
  if (settingPort && millis() - settingTime >= 500) settingPort = nullptr;
  char Uart_Data = 0;
  // 수신 버퍼에 데이터가 있으면 한 번에 한 글자만 처리한다.
  if (port.available())
  {
    Uart_Data = port.read();   // 한 글자 읽기
    // 연결 확인 요청(?)을 보낸 포트를 제어 포트 후보로 확인한다.
    if (Uart_Data == '?') {
      // 다른 포트가 주행 중이면 BUSY로 응답하고 기존 제어권을 유지한다.
      if (drivePort && drivePort != &port) {
        port.println(F("BUSY"));
        return;
      }
      settingPort = nullptr;
      lanePort = &port;
    }
    // 현재 제어 포트에서 보낸 구버전 정지 명령(~)을 H로 변환한다.
    if (Uart_Data == '~' && lanePort == &port) Uart_Data = 'H';
    // COM2 연결 확인 요청에는 COM2 전용 식별자를 반환한다.
    if (&port == &Serial2 && Uart_Data == '?') {
      port.println(F("LANE_USB:500:PIVOT:COM2"));
      return;
    }
    // USB 직결과 블루투스 연결에는 각 포트에 맞는 식별자를 반환한다.
    if (Uart_Data == '?') {
      port.println(&port != &Serial3 ? "LANE_USB:500:PIVOT" : "LANE3:500:PIVOT");
      return;
    }
    // 소문자 명령을 대문자로 통일한다.
    if (Uart_Data >= 'a' && Uart_Data <= 'z') Uart_Data -= 32;
    const bool motion = Uart_Data && strchr("YUJNBTGVFKXZCD", Uart_Data);
    // COM2에서만 별도의 자동주행 시작 절차를 처리한다.
    if (&port == &Serial2) {
      // 시작 요청(!)을 받으면 제어권과 초기 속도를 설정할 수 있는지 확인한다.
      if (Uart_Data == '!') {
        // 이미 주행 중이면 시작을 거부하고, 정지 상태면 1단으로 설정해 승인한다.
        if (drivePort) {
          port.println(F("COM2 BUSY"));
        } else {
          settingPort = nullptr;
          lanePort = &port;
          speedLevel = 1;
          Motor_PWM = SPEED_PWM1;
          port.println(F("COM2 AUTO"));
        }
        return;
      }
    }
    // 모든 포트의 정지 명령(H)을 우선 처리하고 주행 상태를 초기화한다.
    if (Uart_Data == 'H') {
      settingPort = nullptr;
      STOP();
      drivePort = nullptr;
      preCmd = curCmd = 'H';
      M_LOG("Stop!\r\n");
      return;
    }
    // 선택된 제어 포트 이외의 명령은 무시한다.
    if (lanePort != &port) return;
    // 다른 포트가 주행 중이면 명령이 섞이지 않도록 처리를 중단한다.
    if (drivePort && drivePort != &port) {
      // COM2 요청에는 주행 중임을 알리는 응답을 보낸다.
      if (&port == &Serial2) port.println(F("COM2 BUSY"));
      return;
    }
    // R followed by exactly two digits (00~12). Stop always has priority.
    if (Uart_Data == 'R') {
      settingPort = &port; digits = 0; value = 0; settingTime = millis();
      return;
    }
    if (settingPort == &port) {
      if (Uart_Data >= '0' && Uart_Data <= '9') {
        value = value * 10 + Uart_Data - '0';
        if (++digits == 2) {
          settingPort = nullptr;
          if (value <= 12) {
            turnLevel = value;
            port.print(F("TURN LEVEL=")); port.println(turnLevel);
            if (drivePort == &port && (curCmd == 'Z' || curCmd == 'X')) cmdProcess(curCmd);
          } else port.println(F("ERR TURN LEVEL"));
        }
        return;
      }
      settingPort = nullptr;
      port.println(F("ERR TURN FORMAT"));
      return;
    }
    if (motion) {
      lastSerialMotion = millis();
      drivePort = &port;
      curCmd = Uart_Data;
      if (preCmd != curCmd) {
        cmdProcess(curCmd);
        if (&port == &Serial2) {
          port.print(F("COM2 ACK ")); port.print(curCmd);
          port.print(F(" PWM=")); port.println(Motor_PWM);
        }
      }
      preCmd = curCmd;
    } else if (Uart_Data >= '1' && Uart_Data <= '5') {
      cmdProcess(Uart_Data);
      if (drivePort == &port) cmdProcess(curCmd);
    } else if (Uart_Data == 'P') {
      cmdProcess(Uart_Data);
      port.print(F("PWM=")); port.print(Motor_PWM);
      port.print(F(" TURN LEVEL=")); port.println(turnLevel);
    }

  }
}

// ---------------- 핀 초기화 ----------------
void IO_init()
{
  pinMode(PWMA, OUTPUT);
  pinMode(DIRA1, OUTPUT); pinMode(DIRA2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(DIRB1, OUTPUT); pinMode(DIRB2, OUTPUT);

  pinMode(PWMC, OUTPUT);
  pinMode(DIRC1, OUTPUT); pinMode(DIRC2, OUTPUT);

  pinMode(PWMD, OUTPUT);
  pinMode(DIRD1, OUTPUT); pinMode(DIRD2, OUTPUT);

  STOP();
}

void setup()
{
  Serial.begin(SERIAL_BAUD);
  Serial.println("start!!!");
  Serial2.begin(SERIAL_BAUD);
  Serial3.begin(SERIAL_BAUD);
  IO_init();
  M_LOG("Mecanum ready\r\n");
}

void loop()
{
  // 통신 타임아웃 검사
  if (drivePort && millis() - lastSerialMotion >= DRIVE_TIMEOUT_MS) {
    STOP();
    preCmd = curCmd = 'H';
    drivePort->println("BT_TIMEOUT");
    drivePort = nullptr;
  }
  UART_Control(Serial);   // Jetson과 USB 케이블로 직접 연결
  UART_Control(Serial3);  // HC-05 Serial3
  UART_Control(Serial2);  // COM2: Jetson USB-TTL
  delay(1);
}
