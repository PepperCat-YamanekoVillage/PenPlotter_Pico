#include <Arduino.h>
#include <Servo.h>
#include <AccelStepper.h>

// ===== ピン設定 (AGENTS.md 準拠) =====
// X軸ステッピングモーター: GPIO 21, 19, 20, 18
// Y軸ステッピングモーター: GPIO 10, 12, 11, 13
// サーボ (SG90, ペンUp/Down): GPIO 22

AccelStepper stepperX(AccelStepper::HALF4WIRE, 10, 12, 11, 13);
AccelStepper stepperY(AccelStepper::HALF4WIRE, 21, 19, 20, 18);

Servo penServo;
const int SERVO_PIN = 22;

// ===== パラメータ =====
#define STEPS_PER_MM  100    // 1mmあたりのステップ数 (要キャリブレーション)
#define MAX_SPEED     800.0
#define ACCELERATION  400.0

#define PEN_UP_ANGLE   80   // ペンを上げた角度
#define PEN_DOWN_ANGLE 95   // ペンを下ろした角度

// ===== 状態変数 =====
float currentX = 0.0;  // 現在位置 (mm)
float currentY = 0.0;
bool penDown = false;

// Gcodeパース用バッファ
String inputBuffer = "";

// ===== 関数プロトタイプ =====
void processCommand(String line);
void executeG0(float x, float y);
void executeG1(float x, float y, float feedRate);
void executeArc(float endX, float endY, float offsetI, float offsetJ, bool clockwise, float feedRate);
void setPenUp();
void setPenDown();
void homeAxes();
float parseParam(const String &line, char param, float defaultVal);
bool hasParam(const String &line, char param);
void waitForSteppers();

// ===== セットアップ =====
void setup() {
  Serial.begin(115200);

  // サーボ初期化
  penServo.attach(SERVO_PIN);
  setPenUp();

  // ステッパー初期化 (_firmware_sample準拠)
  stepperX.setMaxSpeed(MAX_SPEED);
  stepperX.setAcceleration(ACCELERATION);
  stepperY.setMaxSpeed(MAX_SPEED);
  stepperY.setAcceleration(ACCELERATION);

  // 起動メッセージ
  delay(500);
  Serial.println("OK PLOTTER READY");
}

// ===== メインループ =====
void loop() {
  // シリアルからGcodeコマンドを受信
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      inputBuffer.trim();
      if (inputBuffer.length() > 0) {
        processCommand(inputBuffer);
      }
      inputBuffer = "";
    } else {
      inputBuffer += c;
    }
  }

  // ステッパーを常に駆動 (非ブロッキング)
  stepperX.run();
  stepperY.run();
}

// ===== Gcodeコマンド処理 =====
void processCommand(String line) {
  // コメント除去
  int commentIdx = line.indexOf(';');
  if (commentIdx >= 0) {
    line = line.substring(0, commentIdx);
  }
  line.trim();
  line.toUpperCase();

  if (line.length() == 0) {
    Serial.println("OK");
    return;
  }

  char cmd = line.charAt(0);

  if (cmd == 'G') {
    int code = line.substring(1).toInt();

    switch (code) {
      case 0: {
        // G0 - 早送り移動 (ペンを上げて移動)
        float x = parseParam(line, 'X', currentX);
        float y = parseParam(line, 'Y', currentY);
        executeG0(x, y);
        break;
      }
      case 1: {
        // G1 - 直線補間移動 (描画移動)
        float x = parseParam(line, 'X', currentX);
        float y = parseParam(line, 'Y', currentY);
        float f = parseParam(line, 'F', 500.0);
        executeG1(x, y, f);
        break;
      }
      case 2:
      case 3: {
        // G2 - 時計回り円弧補間 / G3 - 反時計回り円弧補間
        float x = parseParam(line, 'X', currentX);
        float y = parseParam(line, 'Y', currentY);
        float i = parseParam(line, 'I', 0.0);
        float j = parseParam(line, 'J', 0.0);
        float f = parseParam(line, 'F', 500.0);
        executeArc(x, y, i, j, (code == 2), f);
        break;
      }
      case 28: {
        // G28 - ホーミング
        homeAxes();
        break;
      }
      case 90: {
        // G90 - 絶対座標モード (デフォルト、何もしない)
        Serial.println("OK");
        break;
      }
      case 91: {
        // G91 - 相対座標モード (未対応)
        Serial.println("OK");
        break;
      }
      case 92: {
        // G92 - 現在位置を原点に設定
        float x = parseParam(line, 'X', 0.0);
        float y = parseParam(line, 'Y', 0.0);
        bool hasX = hasParam(line, 'X');
        bool hasY = hasParam(line, 'Y');
        // パラメータなし → 両軸とも0にリセット
        if (!hasX && !hasY) {
          x = 0.0;
          y = 0.0;
        }
        long newStepsX = (long)(x * STEPS_PER_MM);
        long newStepsY = (long)(y * STEPS_PER_MM);
        stepperX.setCurrentPosition(newStepsX);
        stepperY.setCurrentPosition(newStepsY);
        currentX = x;
        currentY = y;
        Serial.println("OK ORIGIN SET");
        break;
      }
      default:
        Serial.print("ERR UNKNOWN G");
        Serial.println(code);
        break;
    }
  } else if (cmd == 'M') {
    int code = line.substring(1).toInt();

    switch (code) {
      case 3: {
        // M3 - ペンダウン (スピンドルON = ペン下ろす)
        setPenDown();
        Serial.println("OK PEN DOWN");
        break;
      }
      case 5: {
        // M5 - ペンアップ (スピンドルOFF = ペン上げる)
        setPenUp();
        Serial.println("OK PEN UP");
        break;
      }
      case 17: {
        // M17 - モーター有効化 (特に処理不要)
        Serial.println("OK");
        break;
      }
      case 18: {
        // M18 - モーター無効化
        stepperX.disableOutputs();
        stepperY.disableOutputs();
        Serial.println("OK MOTORS OFF");
        break;
      }
      case 114: {
        // M114 - 現在位置報告
        Serial.print("X:");
        Serial.print(currentX, 2);
        Serial.print(" Y:");
        Serial.print(currentY, 2);
        Serial.print(" PEN:");
        Serial.println(penDown ? "DOWN" : "UP");
        break;
      }
      default:
        Serial.print("ERR UNKNOWN M");
        Serial.println(code);
        break;
    }
  } else {
    Serial.println("ERR UNKNOWN CMD");
  }
}

// ===== G0: 早送り移動 (ペンは上げたまま) =====
void executeG0(float x, float y) {
  long targetStepsX = (long)(x * STEPS_PER_MM);
  long targetStepsY = (long)(y * STEPS_PER_MM);

  stepperX.setMaxSpeed(MAX_SPEED);
  stepperY.setMaxSpeed(MAX_SPEED);

  stepperX.moveTo(targetStepsX);
  stepperY.moveTo(targetStepsY);

  waitForSteppers();

  currentX = x;
  currentY = y;
  Serial.println("OK");
}

// ===== G1: 直線補間移動 (描画用) =====
void executeG1(float x, float y, float feedRate) {
  long targetStepsX = (long)(x * STEPS_PER_MM);
  long targetStepsY = (long)(y * STEPS_PER_MM);

  // フィードレートをステップ速度に変換
  float speed = feedRate * STEPS_PER_MM / 60.0;
  if (speed > MAX_SPEED) speed = MAX_SPEED;
  if (speed < 10) speed = 10;

  // 距離に基づいて各軸の速度を調整 (直線補間)
  float dx = x - currentX;
  float dy = y - currentY;
  float dist = sqrt(dx * dx + dy * dy);

  if (dist < 0.01) {
    Serial.println("OK");
    return;
  }

  float speedX = speed * fabs(dx) / dist;
  float speedY = speed * fabs(dy) / dist;

  if (speedX < 1) speedX = 1;
  if (speedY < 1) speedY = 1;

  stepperX.setMaxSpeed(speedX);
  stepperY.setMaxSpeed(speedY);

  stepperX.moveTo(targetStepsX);
  stepperY.moveTo(targetStepsY);

  waitForSteppers();

  currentX = x;
  currentY = y;
  Serial.println("OK");
}

// ===== G2/G3: 円弧補間移動 =====
void executeArc(float endX, float endY, float offsetI, float offsetJ, bool clockwise, float feedRate) {
  // 円弧の中心座標
  float centerX = currentX + offsetI;
  float centerY = currentY + offsetJ;

  // 半径
  float r = sqrt(offsetI * offsetI + offsetJ * offsetJ);
  if (r < 0.01) {
    // 半径が小さすぎる場合は直線で代替
    executeG1(endX, endY, feedRate);
    return;
  }

  // 開始角度と終了角度
  float startAngle = atan2(currentY - centerY, currentX - centerX);
  float endAngle = atan2(endY - centerY, endX - centerX);

  // 回転方向に応じた角度差を計算
  float angleDiff;
  if (clockwise) {
    // G2: 時計回り (角度減少方向)
    angleDiff = startAngle - endAngle;
    if (angleDiff <= 0) angleDiff += 2.0 * PI;
    angleDiff = -angleDiff;  // 負方向
  } else {
    // G3: 反時計回り (角度増加方向)
    angleDiff = endAngle - startAngle;
    if (angleDiff <= 0) angleDiff += 2.0 * PI;
  }

  // 円弧を微小直線セグメントに分割
  // セグメント長が約0.5mmになるよう分割数を決定
  float arcLength = fabs(angleDiff) * r;
  int segments = (int)(arcLength / 0.5);
  if (segments < 4) segments = 4;
  if (segments > 200) segments = 200;

  float angleStep = angleDiff / segments;

  // フィードレート → ステップ速度
  float speed = feedRate * STEPS_PER_MM / 60.0;
  if (speed > MAX_SPEED) speed = MAX_SPEED;
  if (speed < 10) speed = 10;

  // 各セグメントを順に実行
  for (int seg = 1; seg <= segments; seg++) {
    float angle = startAngle + angleStep * seg;
    float nx, ny;

    if (seg == segments) {
      // 最終セグメントは正確な終点座標を使用
      nx = endX;
      ny = endY;
    } else {
      nx = centerX + r * cos(angle);
      ny = centerY + r * sin(angle);
    }

    long targetStepsX = (long)(nx * STEPS_PER_MM);
    long targetStepsY = (long)(ny * STEPS_PER_MM);

    // セグメントごとの速度調整
    float dx = nx - currentX;
    float dy = ny - currentY;
    float dist = sqrt(dx * dx + dy * dy);

    if (dist < 0.001) continue;

    float speedX = speed * fabs(dx) / dist;
    float speedY = speed * fabs(dy) / dist;
    if (speedX < 1) speedX = 1;
    if (speedY < 1) speedY = 1;

    stepperX.setMaxSpeed(speedX);
    stepperY.setMaxSpeed(speedY);

    stepperX.moveTo(targetStepsX);
    stepperY.moveTo(targetStepsY);

    waitForSteppers();

    currentX = nx;
    currentY = ny;
  }

  Serial.println("OK");
}

// ===== ペン制御 =====

int currentPenAngle = PEN_UP_ANGLE;

void moveServoSmoothly(int targetAngle) {
  int startAngle = currentPenAngle;
  int distance = abs(targetAngle - startAngle);
  if (distance == 0) return;

  // SG90向けの調整値
  int minDelay = 12;    // 最速時。これ以上速いとSG90が脱調しやすくなります
  int maxDelay = 35;    // 動き出しと停止直前。優しく着地させるための値
  float accelStep = 0.25; // 全体の25%を加速、25%を減速に割り当て（より滑らかに）

  for (int i = 0; i <= distance; i++) {
    float progress = (float)i / distance;
    int wait;

    if (progress < accelStep) {
      // 加速：max -> min へ
      wait = map(i, 0, distance * accelStep, maxDelay, minDelay);
    } else if (progress > (1.0 - accelStep)) {
      // 減速：min -> max へ
      wait = map(i, distance * (1.0 - accelStep), distance, minDelay, maxDelay);
    } else {
      // 定速
      wait = minDelay;
    }

    penServo.write((targetAngle > startAngle) ? (startAngle + i) : (startAngle - i));
    delay(wait);
  }
  currentPenAngle = targetAngle;
}

void setPenUp() {
  if (!penDown) return;
  
  moveServoSmoothly(PEN_UP_ANGLE);
  penDown = false;
  delay(200);
}

void setPenDown() {
  if (penDown) return; // すでに下がっていれば何もしない
  
  moveServoSmoothly(PEN_DOWN_ANGLE);
  penDown = true;
  delay(200);
}

// ===== ホーミング =====
void homeAxes() {
  // リミットスイッチがないため、現在位置を原点にリセット
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  currentX = 0.0;
  currentY = 0.0;
  setPenUp();
  Serial.println("OK HOMED");
}

// ===== ユーティリティ =====

// Gcodeパラメータ抽出 (例: "G1 X10.5 Y20" から X=10.5 を取得)
float parseParam(const String &line, char param, float defaultVal) {
  int idx = line.indexOf(param);
  if (idx < 0) return defaultVal;

  String val = "";
  for (int i = idx + 1; i < (int)line.length(); i++) {
    char c = line.charAt(i);
    if (c == '-' || c == '.' || (c >= '0' && c <= '9')) {
      val += c;
    } else {
      break;
    }
  }

  if (val.length() == 0) return defaultVal;
  return val.toFloat();
}

// パラメータの存在確認
bool hasParam(const String &line, char param) {
  return line.indexOf(param) >= 0;
}

// 両軸が目標位置に到達するまで待機
void waitForSteppers() {
  while (stepperX.distanceToGo() != 0 || stepperY.distanceToGo() != 0) {
    stepperX.run();
    stepperY.run();
  }
}
