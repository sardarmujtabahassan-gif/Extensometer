#include <MCUFRIEND_kbv.h>
#include <Adafruit_GFX.h>
#include <Keypad.h>
#include <SdFat.h> 
#include "HX711.h"
#include <math.h> 

// ================== SAM ARCHITECTURE DTOSTRF COMPATIBILITY ==================
#if defined(ARDUINO_ARCH_SAM)
char *dtostrf(double val, signed char width, unsigned char prec, char *sout) {
  char fmt[20];
  sprintf(fmt, "%%%d.%df", width, prec);
  sprintf(sout, fmt, val);
  return sout;
}
#endif

MCUFRIEND_kbv tft;

// ================== COLORS (16-BIT RGB565) ==================
#define BLACK    0x0000
#define WHITE    0xFFFF
#define GREEN    0x07E0
#define YELLOW   0xFFE0
#define RED      0xF800
#define BLUE     0x001F
#define CYAN     0x07FF
#define ORANGE   0xFD20
#define DARKGREY 0x31A6

// ================== SD CARD SOFTWARE SPI ==================
const uint8_t SD_CS_PIN     = 10;
const uint8_t SOFT_MOSI_PIN = 11; 
const uint8_t SOFT_MISO_PIN = 12; 
const uint8_t SOFT_SCK_PIN  = 13; 

SdFatSoftSpi<SOFT_MISO_PIN, SOFT_MOSI_PIN, SOFT_SCK_PIN> SD;
File dataFile;
String currentFileName = "NO SD";
bool sdWorking = false;

// ================== KEYPAD SETUP ==================
const byte ROWS = 4; 
const byte COLS = 4; 
char keys[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};

// Keypad sequence: Rows on Outer (51, 49, 47, 45) | Cols on Inner (50, 48, 46, 44)
byte rowPins[ROWS] = {51, 49, 47, 45}; 
byte colPins[COLS] = {50, 48, 46, 44}; 
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// ================== SENSOR PINS (ALL ON INNER ROW) ==================
#define ENC_A 38         // Optical Encoder Channel A (Inner Row - Pin 38, Green + 4.7k to 3.3V)
#define ENC_B 36         // Optical Encoder Channel B (Inner Row - Pin 36, White + 4.7k to 3.3V)
#define HX711_SCK 42     // Load Cell Clock (Inner Row - Pin 42)
#define HX711_DT  40     // Load Cell Data  (Inner Row - Pin 40)

// 4X Quadrature Decoder Look-Up Table (Glitch-Free State Machine)
volatile long encoderPosition = 0;
volatile uint8_t lastEncodedState = 0;
const int8_t quadLookupTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

const int PPR = 2400;      // 600 PPR optical disk x 4 state changes = 2400 counts/rev
const float pitch = 5.0;   // 5.0 mm lead screw travel per rotation

HX711 scale;
float calibration_factor = 4300.0; 
bool loadCellPresent = false;

// ================== SYSTEM VARIABLES ==================
const int NUM_FIELDS = 4;
String fieldValues[NUM_FIELDS] = {"", "", "", ""};
String fieldLabels[NUM_FIELDS] = {"Outputs/sec:", "Gauge L.(mm):", "Width (mm):", "Thick (mm):"};
int fieldY_Positions[NUM_FIELDS] = {80, 130, 180, 230}; 
int selectedField = 0; 

enum SystemState { HOME, ABOUT, INSTRUCTIONS, SD_ERROR, MENU, VIEW_SELECT, RUNNING, DONE };
SystemState currentState = HOME;

float gauge_length = 50.0, width = 10.0, thickness = 2.0, area = 20.0;
unsigned long logInterval = 100; 
unsigned long startTime = 0, lastScreenUpdate = 0, lastLogTime = 0;

float latestDisp = 0.0;
float latestForce = 0.0;
float latestStrain = 0.0;
float latestStress = 0.0;
float maxForceRecorded = 0.0;

// ================== DYNAMIC MATERIALS METRICS ==================
float maxStressRecorded = 0.0;
float liveElasticModulus = 0.0;     
float liveStrainRate = 0.0;         
String materialState = "ELASTIC";   

float startElasticStrain = 0.0;
float startElasticStress = 0.0;
float endElasticStrain = 0.0;
float endElasticStress = 0.0;
float strainAtLastRateCheck = 0.0;
unsigned long lastRateTime = 0;

// ================== DISPLAY ENGINE ARRAYS ==================
uint8_t activeView = 0; // 0 = Table, 1 = Plot

float dispHistory[8]   = {0,0,0,0,0,0,0,0};
float forceHistory[8]  = {0,0,0,0,0,0,0,0};
float stressHistory[8] = {0,0,0,0,0,0,0,0};
float strainHistory[8] = {0,0,0,0,0,0,0,0};
int historyCount = 0; 

const int MAX_PLOT_POINTS = 1200;
float plotStrain[MAX_PLOT_POINTS];
float plotStress[MAX_PLOT_POINTS];
int plotCount = 0;
float max_Strain = 0.01;
float max_Stress = 1.0;

// ================== FUNCTION PROTOTYPES ==================
void playSplashScreen();
void playSecondSplashScreen();
void drawHomeUI();
void handleHome(char key);
void drawAboutUI();
void handleAbout(char key);
void drawInstructionsUI();
void handleInstructions(char key);
void proceedToMenu();
bool checkSDCardSilent();
void drawSDErrorUI();
void handleSDError(char key);
void handleMenu(char key);
void drawViewSelectUI();
void handleViewSelect(char key);
void startExperiment();
void setupTableView();
void setupGraphView();
void drawSplitDashboard();
void updateSplitDashboard();
void handleRunning(char key);
void showDoneScreen();
void handleDone(char key);
void resetToHome();
void updateEncoder();
void drawMenuUI();
void drawMenuFooter();
void updateSingleField(int index);
void updateLabelHighlight(int index);
void updateAllFields();
void saveScreenBMP(String bmpName);

// ================== HARDWARE ISR ==================
void updateEncoder() {
  uint8_t a = digitalRead(ENC_A); 
  uint8_t b = digitalRead(ENC_B);
  lastEncodedState = ((lastEncodedState & 0x03) << 2) | ((a << 1) | b);
  encoderPosition += quadLookupTable[lastEncodedState & 0x0F];
}

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  
  tft.reset(); 
  uint16_t ID = tft.readID();
  if (ID == 0xD3D3 || ID == 0xFFFF || ID == 0x0000) ID = 0x9486; 
  tft.begin(ID);
  tft.setRotation(1); 

  keypad.setDebounceTime(50);
  
  pinMode(SD_CS_PIN, OUTPUT);
  digitalWrite(SD_CS_PIN, HIGH);

  // Both internal pull-ups and external PCB pull-ups safely cooperate to hold 3.3V
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  
  lastEncodedState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), updateEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), updateEncoder, CHANGE);

  scale.begin(HX711_DT, HX711_SCK);
  scale.set_scale(calibration_factor);

  playSplashScreen();
  playSecondSplashScreen();
  drawHomeUI(); 
}

// ================== MAIN LOOP ==================
void loop() {
  char key = keypad.getKey(); 
  
  if (currentState == HOME) handleHome(key);
  else if (currentState == ABOUT) handleAbout(key);
  else if (currentState == INSTRUCTIONS) handleInstructions(key);
  else if (currentState == SD_ERROR) handleSDError(key);
  else if (currentState == MENU) handleMenu(key);
  else if (currentState == VIEW_SELECT) handleViewSelect(key);
  else if (currentState == RUNNING) handleRunning(key);
  else if (currentState == DONE) handleDone(key);
}

// ================== FIRST SPLASH SCREEN ==================
void playSplashScreen() {
  tft.fillScreen(BLACK);
  for (int step = 0; step <= 25; step++) {
    uint8_t cLevel = step * 10; 
    uint16_t deptColor  = tft.color565(0, cLevel, cLevel); 
    uint16_t pieasColor = tft.color565(cLevel, cLevel, 0); 
    
    tft.setTextSize(3); tft.setTextColor(deptColor, BLACK);
    tft.setCursor(123, 80);  tft.print("Department of");
    tft.setCursor(42, 115);  tft.print("Mechanical Engineering");

    tft.setTextSize(2); tft.setTextColor(pieasColor, BLACK);
    tft.setCursor(42, 180); tft.print("Pakistan Institute of Engineering");
    tft.setCursor(120, 205); tft.print("and Applied Sciences");
    delay(15); 
  }
  delay(500); 
  for (int step = 25; step >= 0; step--) {
    uint8_t cLevel = step * 10; 
    uint16_t deptColor  = tft.color565(0, cLevel, cLevel); 
    uint16_t pieasColor = tft.color565(cLevel, cLevel, 0); 
    
    tft.setTextSize(3); tft.setTextColor(deptColor, BLACK);
    tft.setCursor(123, 80);  tft.print("Department of");
    tft.setCursor(42, 115);  tft.print("Mechanical Engineering");

    tft.setTextSize(2); tft.setTextColor(pieasColor, BLACK);
    tft.setCursor(42, 180); tft.print("Pakistan Institute of Engineering");
    tft.setCursor(120, 205); tft.print("and Applied Sciences");
    delay(15); 
  }
}

// ================== SECOND SPLASH SCREEN ==================
void playSecondSplashScreen() {
  tft.fillScreen(BLACK);
  for (int step = 0; step <= 25; step++) {
    uint8_t cLevel = step * 10; 
    uint16_t cyanFade = tft.color565(0, cLevel, cLevel); 
    uint16_t whiteFade = tft.color565(cLevel, cLevel, cLevel); 
    uint16_t orangeFade = tft.color565(cLevel, cLevel/2, 0); 
    
    tft.setTextSize(3); tft.setTextColor(cyanFade, BLACK);
    tft.setCursor(60, 60); tft.print("Digital Extensometer");
    
    tft.setTextSize(2); tft.setTextColor(whiteFade, BLACK);
    tft.setCursor(55, 130); tft.print("Designed by: Mujtaba Hassan & Co.");
    
    tft.setTextColor(orangeFade, BLACK);
    tft.setCursor(55, 190); tft.print("Supervised by: Dr. Zahid Iqbal");
    delay(15); 
  }
  delay(500); 
  for (int step = 25; step >= 0; step--) {
    uint8_t cLevel = step * 10; 
    uint16_t cyanFade = tft.color565(0, cLevel, cLevel); 
    uint16_t whiteFade = tft.color565(cLevel, cLevel, cLevel); 
    uint16_t orangeFade = tft.color565(cLevel, cLevel/2, 0); 
    
    tft.setTextSize(3); tft.setTextColor(cyanFade, BLACK);
    tft.setCursor(60, 60); tft.print("Digital Extensometer");
    
    tft.setTextSize(2); tft.setTextColor(whiteFade, BLACK);
    tft.setCursor(55, 130); tft.print("Designed by: Mujtaba Hassan & Co.");
    
    tft.setTextColor(orangeFade, BLACK);
    tft.setCursor(55, 190); tft.print("Supervised by: Dr. Zahid Iqbal");
    delay(15); 
  }
}

// ================== MODE 0: HOME SCREEN ==================
void drawHomeUI() {
  tft.fillScreen(BLACK);
  tft.drawRect(5, 5, 470, 310, CYAN);

  tft.fillRect(20, 20, 440, 45, BLUE);
  tft.drawRect(20, 20, 440, 45, WHITE);
  tft.setTextColor(YELLOW, BLUE); tft.setTextSize(4);
  tft.setCursor(96, 28); tft.print("EXTENSOMETER");

  tft.drawRect(90, 85, 300, 45, GREEN);
  tft.setTextColor(GREEN, BLACK); tft.setTextSize(3);
  tft.setCursor(114, 98); tft.print("Press 1: START");

  tft.drawRect(90, 140, 300, 45, CYAN);
  tft.setTextColor(CYAN, BLACK); tft.setTextSize(3);
  tft.setCursor(114, 153); tft.print("Press 2: MANUAL");

  tft.drawRect(90, 195, 300, 45, ORANGE);
  tft.setTextColor(ORANGE, BLACK); tft.setTextSize(3);
  tft.setCursor(114, 208); tft.print("Press 3: ABOUT");

  tft.fillRect(0, 290, 480, 30, RED);
  tft.setTextColor(WHITE, RED); tft.setTextSize(2);
  tft.setCursor(24, 297); tft.print("Department of Mechanical Engineering");
}

void handleHome(char key) {
  if (key == '1') {
    proceedToMenu();
  } else if (key == '2') {
    currentState = INSTRUCTIONS;
    drawInstructionsUI();
  } else if (key == '3') {
    currentState = ABOUT;
    drawAboutUI();
  }
}

// ================== MODE 0.3: OPERATIONS MANUAL ==================
void drawInstructionsUI() {
  tft.fillScreen(BLACK);
  tft.drawRect(5, 5, 470, 310, CYAN);
  
  tft.fillRect(10, 10, 460, 40, BLUE);
  tft.drawRect(10, 10, 460, 40, WHITE);
  tft.setTextColor(WHITE, BLUE); tft.setTextSize(2);
  tft.setCursor(80, 22); tft.print("SAFETY & OPERATIONS MANUAL");
  
  tft.setTextColor(WHITE, BLACK); tft.setTextSize(2);
  tft.setCursor(15, 65);  tft.print("1. Keypad guide is shown at screen footer.");
  tft.setCursor(15, 105); tft.print("2. STRICTLY run load cell on 3.3V (not 5V).");
  tft.setCursor(15, 145); tft.print("3. Power encoder on 5V, pullups to 3.3V.");
  tft.setCursor(15, 185); tft.print("4. Watch motor plate to avoid hard crashes.");
  tft.setCursor(15, 225); tft.print("5. SD Card saves raw .CSV and .BMP plots.");
  
  tft.fillRect(0, 280, 480, 40, GREEN);
  tft.setTextColor(BLACK, GREEN); tft.setTextSize(2);
  tft.setCursor(120, 292); tft.print("Press '#' to go BACK");
}

void handleInstructions(char key) {
  if (key == '#') { currentState = HOME; drawHomeUI(); }
}

void proceedToMenu() {
  tft.fillScreen(BLACK);
  tft.setTextColor(WHITE, BLACK); tft.setTextSize(3);
  tft.setCursor(40, 150); tft.print("Checking SD Card...");
  
  if (checkSDCardSilent()) {
    sdWorking = true;
    currentState = MENU;
    drawMenuUI();
    updateAllFields();
  } else {
    sdWorking = false;
    currentState = SD_ERROR;
    drawSDErrorUI();
  }
}

bool checkSDCardSilent() {
  bool initialized = false;
  for (int attempts = 0; attempts < 3; attempts++) {
    if (SD.begin(SD_CS_PIN)) {
      initialized = true;
      break; 
    }
    delay(200); 
  }
  return initialized;
}

void drawSDErrorUI() {
  tft.fillScreen(BLACK);
  tft.drawRect(10, 10, 460, 300, RED);
  tft.drawRect(13, 13, 454, 294, YELLOW);
  
  tft.setTextColor(RED, BLACK); tft.setTextSize(4);
  tft.setCursor(100, 40); tft.print("SD ERROR!");
  
  tft.setTextColor(WHITE, BLACK); tft.setTextSize(2);
  tft.setCursor(40, 110); tft.print("No formatted SD card detected.");
  tft.setCursor(40, 145); tft.print("Data saving features require card.");
  tft.setCursor(40, 180); tft.print("Please insert SD card into slot.");
  
  tft.fillRect(15, 240, 450, 50, RED);
  tft.setTextColor(WHITE, RED); tft.setTextSize(2);
  tft.setCursor(45, 256); tft.print("Press 'D' to RETRY | '#' to EXIT");
}

void handleSDError(char key) {
  if (key == 'D') {
    proceedToMenu();
  } else if (key == '#') {
    currentState = HOME;
    drawHomeUI();
  }
}

// ================== ABOUT CREDITS SCREEN ==================
void drawAboutUI() {
  tft.fillScreen(BLACK);
  tft.drawRect(5, 5, 470, 310, GREEN);
  
  tft.fillRect(20, 15, 440, 55, BLUE);
  tft.drawRect(20, 15, 440, 55, YELLOW);
  tft.setTextColor(WHITE, BLUE); tft.setTextSize(2);
  tft.setCursor(42, 23); tft.print("Pakistan Institute of Engineering");
  tft.setCursor(120, 45); tft.print("& Applied Sciences");

  tft.fillRect(20, 85, 440, 35, RED);
  tft.drawRect(20, 85, 440, 35, CYAN);
  tft.setTextColor(YELLOW, RED); tft.setTextSize(2);
  tft.setCursor(24, 95); tft.print("Department of Mechanical Engineering");

  tft.setTextColor(CYAN, BLACK); tft.setTextSize(3);
  tft.setCursor(60, 140); tft.print("Digital Extensometer");
  tft.drawLine(60, 170, 420, 170, WHITE); 

  tft.setTextColor(WHITE, BLACK); tft.setTextSize(2);
  tft.setCursor(40, 195); tft.print("Designed by:");
  tft.setTextColor(GREEN, BLACK); tft.setCursor(40, 220); tft.print("Mujtaba Hassan & Co.");

  tft.setTextColor(WHITE, BLACK); tft.setTextSize(2);
  tft.setCursor(40, 255); tft.print("Supervisor:");
  tft.setTextColor(ORANGE, BLACK); tft.setCursor(200, 255); tft.print("Dr. Zahid Iqbal");

  tft.fillRect(0, 290, 480, 30, RED);
  tft.setTextColor(WHITE, RED); tft.setTextSize(2);
  tft.setCursor(130, 297); tft.print("Press '#' to go BACK");
}

void handleAbout(char key) {
  if (key == '#') { currentState = HOME; drawHomeUI(); }
}

// ================== MODE 1: MENU (SPECIMEN SETUP) ==================
void handleMenu(char key) {
  if (key) {
    if (key >= '0' && key <= '9') {
      if (fieldValues[selectedField].length() < 7) { fieldValues[selectedField] += key; updateSingleField(selectedField); }
    } else if (key == '*') {
      if (fieldValues[selectedField].indexOf('.') == -1) { fieldValues[selectedField] += "."; updateSingleField(selectedField); }
    } else if (key == 'A') {
      int oldField = selectedField; selectedField--;
      if (selectedField < 0) selectedField = NUM_FIELDS - 1; 
      updateLabelHighlight(oldField); updateLabelHighlight(selectedField);
    } else if (key == 'B') {
      int oldField = selectedField; selectedField++;
      if (selectedField >= NUM_FIELDS) selectedField = 0; 
      updateLabelHighlight(oldField); updateLabelHighlight(selectedField);
    } else if (key == 'C') {
      int len = fieldValues[selectedField].length();
      if (len > 0) { fieldValues[selectedField] = fieldValues[selectedField].substring(0, len - 1); updateSingleField(selectedField); }
    } else if (key == '#') {
      currentState = HOME;
      drawHomeUI();
    } else if (key == 'D') {
      if (fieldValues[0] != "" && fieldValues[1] != "" && fieldValues[2] != "" && fieldValues[3] != "") {
        currentState = VIEW_SELECT;
        drawViewSelectUI();
      } else {
        tft.fillRect(0, 290, 480, 30, RED);
        tft.setTextColor(WHITE, RED); tft.setTextSize(2); tft.setCursor(130, 297); tft.print("FILL ALL FIELDS!");
        delay(1200); drawMenuFooter();
      }
    }
  }
}

// ================== MODE 1.5: DISPLAY SELECTION ==================
void drawViewSelectUI() {
  tft.fillScreen(BLACK);
  tft.drawRect(5, 5, 470, 310, CYAN);

  tft.setTextColor(WHITE, BLACK); tft.setTextSize(3);
  tft.setCursor(55, 40); tft.print("SELECT DISPLAY MODE");
  tft.drawLine(55, 70, 405, 70, YELLOW);

  tft.drawRect(80, 110, 320, 50, GREEN);
  tft.setTextColor(GREEN, BLACK); tft.setTextSize(2);
  tft.setCursor(120, 126); tft.print("1: Live Engineering Table");

  tft.drawRect(80, 180, 320, 50, ORANGE);
  tft.setTextColor(ORANGE, BLACK); tft.setTextSize(2);
  tft.setCursor(120, 196); tft.print("2: Live Engineering Plot");

  tft.fillRect(0, 290, 480, 30, BLUE);
  tft.setTextColor(WHITE, BLUE); tft.setTextSize(2);
  tft.setCursor(20, 297); tft.print("Use keys 1 or 2 to swap during test");
}

void handleViewSelect(char key) {
  if (key == '1') {
    activeView = 0; 
    startExperiment();
  } else if (key == '2') {
    activeView = 1; 
    startExperiment();
  } else if (key == '#') {
    currentState = MENU;
    drawMenuUI();
    updateAllFields();
  }
}

// ================== VIEW GENERATORS (LEFT ZONE: 0 TO 325 PX) ==================
void setupTableView() {
  tft.fillRect(0, 41, 325, 248, BLACK); 
  tft.setTextColor(CYAN, BLACK); tft.setTextSize(1);
  tft.setCursor(5, 60);   tft.print("DISP(mm)");
  tft.setCursor(80, 60);  tft.print("FORCE(N)");
  tft.setCursor(160, 60); tft.print("STRESS(MPa)");
  tft.setCursor(245, 60); tft.print("STRAIN");
  tft.drawLine(0, 75, 325, 75, WHITE); 
  lastScreenUpdate = 0; 
}

void setupGraphView() {
  tft.fillRect(0, 41, 325, 248, BLACK); 
  
  int gX = 45, gY = 60, gH = 210, gW = 265;
  
  tft.drawLine(gX, gY, gX, gY + gH, WHITE); 
  tft.drawLine(gX, gY + gH, gX + gW, gY + gH, WHITE); 
  
  tft.setTextColor(WHITE, BLACK); tft.setTextSize(1);
  tft.setCursor(5, gY); tft.print("Stress");
  tft.setCursor(5, gY+10); tft.print("(MPa)");
  tft.setCursor(5, gY+25); tft.print(max_Stress, 1);
  
  tft.setCursor(gX + gW - 35, gY + gH + 10); tft.print("Strain");
  tft.setCursor(gX + gW - 35, gY + gH - 15); tft.print(max_Strain, 4);

  for(int i = 1; i < plotCount; i++) {
    int x0 = gX + (int)((plotStrain[i-1] / max_Strain) * gW);
    int y0 = (gY + gH) - (int)((plotStress[i-1] / max_Stress) * gH);
    int x1 = gX + (int)((plotStrain[i] / max_Strain) * gW);
    int y1 = (gY + gH) - (int)((plotStress[i] / max_Stress) * gH);
    
    if(x0 < gX) x0 = gX; if(x0 > gX+gW) x0 = gX+gW;
    if(x1 < gX) x1 = gX; if(x1 > gX+gW) x1 = gX+gW;
    if(y0 < gY) y0 = gY; if(y0 > gY+gH) y0 = gY+gH;
    if(y1 < gY) y1 = gY; if(y1 > gY+gH) y1 = gY+gH;
    
    tft.drawLine(x0, y0, x1, y1, YELLOW);
  }
}

// ================== SPLIT-SCREEN METRIC DASHBOARD ==================
void drawSplitDashboard() {
  tft.fillRect(326, 41, 154, 248, BLACK);
  tft.drawLine(325, 41, 325, 289, WHITE); 
  
  tft.setTextColor(YELLOW, BLACK); tft.setTextSize(2);
  tft.setCursor(340, 50); tft.print("LIVE STATS");
  tft.drawLine(335, 72, 470, 72, ORANGE);
  
  tft.setTextSize(1);
  tft.setTextColor(WHITE, BLACK);
  
  tft.setCursor(335, 82);  tft.print("ENCODER PINS:");
  tft.setCursor(335, 135); tft.print("Peak Stress (MPa):");
  tft.setCursor(335, 185); tft.print("E (GPa):");
  tft.setCursor(335, 235); tft.print("State:");
  
  updateSplitDashboard();
}

void updateSplitDashboard() {
  tft.setTextSize(2);
  
  // 1. Live Encoder Pin States & Pulses (Instant Diagnostic Check)
  tft.fillRect(335, 96, 140, 36, BLACK); // Clear previous characters cleanly
  tft.setCursor(335, 96);
  tft.setTextColor(YELLOW, BLACK);
  tft.print("A:"); tft.print(digitalRead(ENC_A));
  tft.print(" B:"); tft.print(digitalRead(ENC_B));
  
  long safePos;
  noInterrupts();
  safePos = encoderPosition;
  interrupts();
  
  tft.setCursor(335, 114);
  tft.print("P:"); tft.print(safePos);
  
  // 2. Peak Stress
  tft.fillRect(335, 155, 140, 18, BLACK);
  tft.setCursor(335, 155);
  tft.setTextColor(CYAN, BLACK);
  tft.print(maxStressRecorded, 1);
  
  // 3. Young's Modulus
  tft.fillRect(335, 205, 140, 18, BLACK);
  tft.setCursor(335, 205);
  tft.setTextColor(GREEN, BLACK);
  if (liveElasticModulus > 0.0) {
    tft.print(liveElasticModulus, 1);
  } else {
    tft.print("Calc...");
  }
  
  // 4. Specimen State
  tft.fillRect(335, 255, 140, 18, BLACK);
  tft.setCursor(335, 255);
  if (materialState == "ELASTIC") {
    tft.setTextColor(GREEN, BLACK);
  } else if (materialState == "YIELDING") {
    tft.setTextColor(YELLOW, BLACK);
  } else {
    tft.setTextColor(RED, BLACK);
  }
  tft.print(materialState);
}

// ================== MODE 2: RUNNING ==================
void startExperiment() {
  float logRate = fieldValues[0].toFloat();
  if (logRate <= 0) logRate = 1; 
  logInterval = 1000.0 / logRate; 
  
  gauge_length = fieldValues[1].toFloat();
  width = fieldValues[2].toFloat();
  thickness = fieldValues[3].toFloat();
  area = width * thickness;
  if (area <= 0) area = 1.0; 
  if (gauge_length <= 0) gauge_length = 1.0;

  tft.fillScreen(BLACK);
  tft.setTextColor(WHITE, BLACK); tft.setTextSize(3);
  tft.setCursor(40, 150); tft.print("Creating Data File...");

  char filename[] = "TEST_000.CSV";
  for (uint16_t i = 1; i < 1000; i++) {
    filename[5] = '0' + i / 100; filename[6] = '0' + (i / 10) % 10; filename[7] = '0' + i % 10;
    if (!SD.exists(filename)) break; 
  }
  currentFileName = String(filename);
  dataFile = SD.open(filename, O_CREAT | O_WRITE);
  if (dataFile) {
    dataFile.println("Time(s),Displacement(mm),Force(N),Stress-Eng(MPa),Strain-Eng,ElasticModulus(GPa),StrainRate(1/s)");
    tft.setTextColor(GREEN, BLACK); tft.setCursor(40, 190); tft.print("FILE OK!");
  } else {
    tft.setTextColor(RED, BLACK); tft.setCursor(40, 190); tft.print("FILE WRITE ERROR!");
    delay(2000);
    resetToHome();
    return;
  }
  delay(1000);

  // Soft Tare Sensor Check (Allows testing even if load cell is unseated/unplugged)
  tft.fillScreen(BLACK);
  tft.setTextColor(WHITE, BLACK); tft.setTextSize(3); 
  tft.setCursor(40, 130); tft.print("Zeroing Sensor...");
  
  unsigned long tareStart = millis();
  loadCellPresent = false;
  while(millis() - tareStart < 1500) {
    if (scale.is_ready()) { 
      scale.tare(); 
      loadCellPresent = true; 
      break; 
    }
  }

  if (loadCellPresent) {
    tft.setTextColor(GREEN, BLACK);
    tft.setCursor(40, 175);
    tft.print("LOAD CELL: ZEROED");
  } else {
    tft.setTextColor(YELLOW, BLACK);
    tft.setCursor(40, 175);
    tft.print("HX711: NOT FOUND");
    tft.setTextSize(2);
    tft.setCursor(40, 215);
    tft.print("(Encoder Mode Active)");
  }
  delay(1000);

  noInterrupts();
  encoderPosition = 0;
  interrupts();

  latestDisp = 0.0;
  latestForce = 0.0;
  latestStrain = 0.0;
  latestStress = 0.0;
  maxForceRecorded = 0.0;
  maxStressRecorded = 0.0;
  liveElasticModulus = 0.0;
  liveStrainRate = 0.0;
  materialState = "ELASTIC";
  
  startElasticStrain = 0.0;
  startElasticStress = 0.0;
  endElasticStrain = 0.0;
  endElasticStress = 0.0;
  strainAtLastRateCheck = 0.0;
  lastRateTime = millis();
  
  historyCount = 0;
  plotCount = 0;
  max_Strain = 0.01;
  max_Stress = 1.0;
  for(int i=0; i<8; i++) { forceHistory[i]=0; dispHistory[i]=0; stressHistory[i]=0; strainHistory[i]=0; }

  tft.fillScreen(BLACK);
  tft.fillRect(0, 0, 480, 40, BLUE); 
  tft.setTextColor(WHITE, BLUE); tft.setTextSize(3); tft.setCursor(15, 10); 
  tft.print("REC: "); tft.setTextColor(YELLOW, BLUE); tft.print(currentFileName);
  
  if (activeView == 0) setupTableView();
  else if (activeView == 1) setupGraphView();

  drawSplitDashboard();

  tft.fillRect(0, 290, 480, 30, RED); 
  tft.setTextColor(WHITE, RED); tft.setTextSize(2); tft.setCursor(15, 297);
  tft.print("1:TABLE  2:PLOT  C:STOP TEST");
  
  startTime = millis(); 
  lastLogTime = millis();
  currentState = RUNNING;
}

void handleRunning(char key) {
  if (key == '1' && activeView != 0) {
    activeView = 0;
    setupTableView();
  } else if (key == '2' && activeView != 1) {
    activeView = 1;
    setupGraphView();
  } else if (key == 'C') { 
    if (sdWorking && dataFile) dataFile.close(); 
    showDoneScreen();
    currentState = DONE;
    return;
  }

  unsigned long now = millis();
  float time_sec = (now - startTime) / 1000.0;
  
  // Safe atomic read of volatile encoder counts
  long safePosition;
  noInterrupts();
  safePosition = encoderPosition;
  interrupts();

  latestDisp = ((float)safePosition / PPR) * pitch;
  latestStrain = (gauge_length > 0) ? (latestDisp / gauge_length) : 0.0;

  if (loadCellPresent && scale.is_ready()) {
    latestForce = scale.get_units(1);
    if (latestForce < 0) latestForce = 0;
    latestStress = (area > 0) ? (latestForce / area) : 0.0;
    
    if (latestForce > maxForceRecorded) maxForceRecorded = latestForce;
    if (latestStress > maxStressRecorded) maxStressRecorded = latestStress;
  }

  // Real-time Young's Modulus (E) calculation
  if (latestStrain >= 0.0002 && startElasticStrain == 0.0) {
    startElasticStrain = latestStrain;
    startElasticStress = latestStress;
  }
  if (latestStrain >= 0.0015 && endElasticStrain == 0.0) {
    endElasticStrain = latestStrain;
    endElasticStress = latestStress;
    float dStrain = endElasticStrain - startElasticStrain;
    if (dStrain > 0.0001) {
      liveElasticModulus = (endElasticStress - startElasticStress) / dStrain / 1000.0;
    }
  }

  // Deformation state estimator
  if (endElasticStrain > 0.0) {
    float instSlope = 0.0;
    if (plotCount > 5) {
      float dStr = plotStrain[plotCount-1] - plotStrain[plotCount-5];
      float dStres = plotStress[plotCount-1] - plotStress[plotCount-5];
      if (dStr > 0.0) instSlope = dStres / dStr / 1000.0;
    }
    if (instSlope > 0.0 && instSlope < (0.4 * liveElasticModulus)) {
      materialState = "PLASTIC";
    } else {
      materialState = "YIELDING";
    }
  } else {
    materialState = "ELASTIC";
  }

  // Strain rate calculation (updated every 500ms)
  if (now - lastRateTime >= 500) {
    float dStrain = latestStrain - strainAtLastRateCheck;
    float dT = (now - lastRateTime) / 1000.0;
    if (dT > 0.0) liveStrainRate = dStrain / dT;
    strainAtLastRateCheck = latestStrain;
    lastRateTime = now;
  }

  // SD Logging
  if (now - lastLogTime >= logInterval) {
    lastLogTime = now;
    if (sdWorking && dataFile) {
      dataFile.print(time_sec, 2); dataFile.print(",");
      dataFile.print(latestDisp, 3); dataFile.print(",");
      dataFile.print(latestForce, 2); dataFile.print(",");
      dataFile.print(latestStress, 3); dataFile.print(",");
      dataFile.print(latestStrain, 4); dataFile.print(",");
      dataFile.print(liveElasticModulus, 2); dataFile.print(",");
      dataFile.println(liveStrainRate, 4);
      dataFile.flush();
    }
  }

  // Live Screen Refresh Engine
  if (now - lastScreenUpdate >= logInterval) {
    lastScreenUpdate = now;
    
    if (historyCount < 8) {
      dispHistory[historyCount]  = latestDisp;
      forceHistory[historyCount] = latestForce;
      stressHistory[historyCount] = latestStress;
      strainHistory[historyCount] = latestStrain;
      historyCount++;
    } else {
      for(int i = 0; i < 7; i++) {
        dispHistory[i] = dispHistory[i+1];
        forceHistory[i] = forceHistory[i+1];
        stressHistory[i] = stressHistory[i+1];
        strainHistory[i] = strainHistory[i+1];
      }
      dispHistory[7]  = latestDisp;  forceHistory[7] = latestForce;
      stressHistory[7] = latestStress; strainHistory[7] = latestStrain;
    }

    if (plotCount < MAX_PLOT_POINTS) {
      plotStrain[plotCount] = latestStrain; 
      plotStress[plotCount] = latestStress; 
      plotCount++;
    }

    updateSplitDashboard();

    if (activeView == 0) {
      tft.fillRect(0, 80, 325, 208, BLACK); 
      tft.setTextSize(2); 
      for(int i = 0; i < historyCount; i++) {
        uint16_t txtColor = (i == historyCount - 1 ? YELLOW : WHITE);
        tft.setTextColor(txtColor, BLACK); 
        
        int rowY = 85 + (i * 24);
        tft.setCursor(5,   rowY); tft.print(dispHistory[i], 2); 
        tft.setCursor(80,  rowY); tft.print(forceHistory[i], 1); 
        tft.setCursor(160, rowY); tft.print(stressHistory[i], 2); 
        tft.setCursor(245, rowY); tft.print(strainHistory[i], 4); 
      }
    } 
    else if (activeView == 1) {
      bool needsRescale = false;
      while (latestStrain > max_Strain) { max_Strain *= 1.5; needsRescale = true; }
      while (latestStress > max_Stress) { max_Stress *= 1.5; needsRescale = true; }
      
      if (needsRescale) {
        setupGraphView(); 
      } else if (plotCount > 1) {
        int gX = 45, gY = 60, gH = 210, gW = 265;
        
        int x0 = gX + (int)((plotStrain[plotCount-2] / max_Strain) * gW);
        int y0 = (gY + gH) - (int)((plotStress[plotCount-2] / max_Stress) * gH);
        int x1 = gX + (int)((plotStrain[plotCount-1] / max_Strain) * gW);
        int y1 = (gY + gH) - (int)((plotStress[plotCount-1] / max_Stress) * gH);
        
        if(x0 < gX) x0 = gX; if(x0 > gX+gW) x0 = gX+gW;
        if(x1 < gX) x1 = gX; if(x1 > gX+gW) x1 = gX+gW;
        if(y0 < gY) y0 = gY; if(y0 > gY+gH) y0 = gY+gH;
        if(y1 < gY) y1 = gY; if(y1 > gY+gH) y1 = gY+gH;
        
        tft.drawLine(x0, y0, x1, y1, YELLOW);
      }
    }
  }
}

// ================== MODE 3: DONE ==================
void showDoneScreen() {
  tft.fillScreen(BLACK);
  
  String bmpFileName = currentFileName;
  bmpFileName.replace(".CSV", ".BMP");

  if (sdWorking) {
    saveScreenBMP(bmpFileName);
  }

  tft.fillScreen(BLACK);
  tft.fillRect(0, 0, 480, 80, GREEN);
  tft.setTextColor(BLACK, GREEN); tft.setTextSize(4); tft.setCursor(120, 25);
  tft.print("TEST ENDED");
  
  tft.setTextColor(WHITE, BLACK); tft.setTextSize(3); tft.setCursor(40, 110);
  tft.print("Saved to:");
  tft.setTextColor(CYAN, BLACK); tft.setCursor(40, 145);
  tft.print(currentFileName); 
  tft.setCursor(40, 180);
  tft.print(bmpFileName);
  
  tft.setTextColor(YELLOW, BLACK); tft.setCursor(40, 225);
  tft.print("Test Completed!");
  tft.setTextColor(GREEN, BLACK); tft.setCursor(40, 260);
  tft.print("Data & Plot Safely Stored.");

  tft.fillRect(0, 290, 480, 30, BLUE);
  tft.setTextColor(WHITE, BLUE); tft.setTextSize(2); tft.setCursor(110, 297);
  tft.print("PRESS '#' TO RESTART");
}

void handleDone(char key) {
  if (key == '#') resetToHome();
}

void resetToHome() {
  for (int i = 0; i < NUM_FIELDS; i++) fieldValues[i] = "";
  selectedField = 0;
  currentState = HOME;
  drawHomeUI();
}

// ================== SCREEN CAPTURE EXPORTER ==================
void saveScreenBMP(String bmpName) {
  tft.fillRect(0, 290, 480, 30, BLUE);
  tft.setTextColor(WHITE, BLUE); tft.setTextSize(2);
  tft.setCursor(20, 297); tft.print("Saving Screen Graph to SD...");
  
  File bmpFile = SD.open(bmpName.c_str(), O_CREAT | O_WRITE | O_TRUNC);
  if (!bmpFile) {
    Serial.println("BMP file open failed");
    return;
  }
  
  uint32_t fileSize = 54 + (320UL * 480UL * 3);
  
  uint8_t header[54] = {
    'B', 'M',
    (uint8_t)(fileSize), (uint8_t)(fileSize >> 8), (uint8_t)(fileSize >> 16), (uint8_t)(fileSize >> 24),
    0, 0, 0, 0,
    54, 0, 0, 0, 
    40, 0, 0, 0, 
    0xE0, 0x01, 0x00, 0x00, // Width: 480
    0x40, 0x01, 0x00, 0x00, // Height: 320
    1, 0,         
    24, 0,        
    0, 0, 0, 0,   
    0, 0, 0, 0,   
    0, 0, 0, 0,   
    0, 0, 0, 0,   
    0, 0, 0, 0,   
    0, 0, 0, 0    
  };
  
  bmpFile.write(header, 54);
  
  static uint8_t rowBuffer[480 * 3]; 
  
  for (int y = 319; y >= 0; y--) {
    int idx = 0;
    for (int x = 0; x < 480; x++) {
      uint16_t color = tft.readPixel(x, y);
      
      uint8_t r = (color & 0xF800) >> 8;
      uint8_t g = (color & 0x07E0) >> 3;
      uint8_t b = (color & 0x001F) << 3;
      
      rowBuffer[idx++] = b;
      rowBuffer[idx++] = g;
      rowBuffer[idx++] = r;
    }
    bmpFile.write(rowBuffer, sizeof(rowBuffer));
  }
  bmpFile.close();
}

// ================== UI DRAWING ==================
void drawMenuUI() {
  tft.fillScreen(BLACK); 
  tft.fillRect(20, 10, 440, 50, BLUE);
  tft.drawRect(18, 8, 444, 54, CYAN);
  tft.drawRect(20, 10, 440, 50, YELLOW);
  tft.setTextSize(3); tft.setTextColor(WHITE, BLUE); tft.setCursor(114, 24);
  tft.print("SPECIMEN SETUP");

  for (int i = 0; i < NUM_FIELDS; i++) tft.drawRect(250, fieldY_Positions[i] - 5, 200, 40, WHITE);
  drawMenuFooter();
}

void drawMenuFooter() {
  tft.fillRect(0, 290, 480, 30, GREEN);
  tft.setTextColor(BLACK, GREEN); tft.setTextSize(2); 
  tft.setCursor(24, 297); tft.print("A:Up B:Dn C:Del *:Dot D:Start #:Back");
}

void updateSingleField(int index) {
  tft.fillRect(252, fieldY_Positions[index] - 3, 196, 36, BLACK); 
  tft.setTextColor(WHITE, BLACK); tft.setTextSize(3); tft.setCursor(260, fieldY_Positions[index] + 2);
  tft.print(fieldValues[index]);
}

void updateLabelHighlight(int index) {
  tft.fillRect(0, fieldY_Positions[index] - 5, 245, 40, BLACK);
  tft.setTextSize(3);
  tft.setTextColor(selectedField == index ? YELLOW : WHITE, BLACK);  
  tft.setCursor(10, fieldY_Positions[index] + 2); tft.print(fieldLabels[index]);
}

void updateAllFields() {
  for (int i = 0; i < NUM_FIELDS; i++) { updateLabelHighlight(i); updateSingleField(i); }
}