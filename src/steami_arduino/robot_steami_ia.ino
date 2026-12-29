/*
   Programme de mise en oeuvre du robot IA 4x4
   Robot équipé de :
   - carte microcontrôleur : STeaMi
   - servo moteur S90 (sonar)
   - capteur US HC-SR04 (sonar)
   - 4 moteurs CC avec codeurs commandés par 2 breakout L298
   - 6 TOF VL53L0X
   - bumper avec 2 switchs
   - stick 8LEDs Neopixel
   - communication BLE (https://apkpure.com/ble-simple-remote/com.ble.remote.simple/download)

   Fonctionne sur les trois releases de la carte STeaMi (V1a, V1b et V1c) :
   la bibliothèque STeaMi (gestionnaire de bibliothèques Arduino) reconnaît
   la release et pilote son écran (OLED 128 x 128 sur V1a/V1b, TFT couleur
   240 x 240 sur V1c).
*/
#ifdef ARDUINO_API_VERSION  // core STM32 3.x (celui qu'installe l'Arduino IDE) : la classe s'appelle Uart
Uart JacdacSerial(PB7, PB6); //déclaration du serial jacdac
#else                       // core STM32 2.x
HardwareSerial JacdacSerial(PB7, PB6); //déclaration du serial jacdac avec la commande hardwareSerial qui le permet
#endif
#include <Servo.h>                // bibliothèque servo
#include <Wire.h>                 // bibliothèque pour liaison I2C
#include "PCF8574.h"              // bibliothèque pour GPIO expanders (https://github.com/RobTillaart/PCF8574)
#include <VL53L0X.h>              // bibliothèque pour TOF
#include <Adafruit_NeoPixel.h>    // bibliothèque pour  Stick LED
#include "STM32TimerInterrupt.h"  // bibliothèque pour timer
#include "STM32_ISR_Timer.h"      // bibliothèque pour timer
#include <STM32duinoBLE.h>        // bibliothèque pour BLE
#include <SteamiBoard.h>          // bibliothèque STeaMi : release de la carte, GPIO expander (boutons)
#include <SteamiDisplay.h>        // bibliothèque STeaMi : écran de la carte (V1a/V1b et V1c)
#include <SteamiAccelerometer.h>  // bibliothèque STeaMi : accéléromètre
#include <SteamiGyroscope.h>      // bibliothèque STeaMi : gyroscope

#define DEBUG
#define Moteur_AVD
#define Moteur_ARD
#define Moteur_AVG
#define Moteur_ARG

// Broches du contrôleur I2C externe (le bus interne I2C1 est géré par la bibliothèque STeaMi)
#define I2C3_SDA PC1
#define I2C3_SCL PC0
// TOF VL53L0X
#define XTOF1 6  // vide droite
#define XTOF2 1  // vide gauche
#define XTOF3 7  // avant droite
#define XTOF4 0  // avant gauche
#define XTOF5 4  // arrière droite
#define XTOF6 3  // arrière gauche
// servo
#define servomotor PA7  // P5
// stick LED Néopixel
#define StickLED PA4  // P4
#define NbLED 8       // nombre de LEDs du stick
// US
#define trigUS 2    // broche trig du capteur US HC-SR04
#define echoUS PC3  // broche echo du capteur US HC-SR04
// Braekout L298 droite
#define IN1_ARD 4
#define IN2_ARD 5
#define ENA_ARD PA9  // P7 PWM
#define IN3_AVD 6
#define IN4_AVD 7
#define ENB_AVD PA5  // P1 PWM
// Braekout L298 gauche
#define IN1_AVG 0
#define IN2_AVG 1
#define ENA_AVG PA6  // P10 PWM
#define IN3_ARG 2
#define IN4_ARG 3
#define ENB_ARG PA8  // P11 PWM

// Codeurs moteurs
#define CO_AVD PC6   // P12
#define CO_ARD PC2   // P9
#define CO_AVG PB15  // P15
#define CO_ARG PB13  // P13

// Bumper
#define BMPD PC5  // P2
#define BMPG PC4  // P0

// BP Menu
#define BP_Menu PA0

// LEDs STeaMi
#define LEDR PC12   // LED RGB STeaMi Rouge
#define LEDG PC11   // LED RGB STeaMi Verte
#define LEDB PC10   // LED RGB STeaMi Bleue
#define LEDBLE PH3  // LED BLE

#define HW_TIMER_INTERVAL_MS 50

#define MAX_NB_CHAR (128)  // buffer BLE

// Correction TOF Robot N°004
#define CorrectionVideD 30
#define CorrectionVideG 40
#define CorrectionAvD 50
#define CorrectionAvG 40
#define CorrectionArrD 50
#define CorrectionArrG 35

// Position du mode "Camera" dans le menu : le seul où la caméra pilote le robot
#define MENU_CAMERA 5
// Sans ordre de la caméra pendant ce temps (en ms), le robot s'arrête
#define SILENCE_CAMERA_MS 500

uint8_t posMenu = 0;
uint8_t lastUp = HIGH;
uint8_t lastDown = HIGH;
uint8_t lastLeft = HIGH;
uint8_t lastRight = HIGH;
uint8_t flagDown = false;   // Position up joystick dans le menu
uint8_t flagUp = false;     // Position down joystick dans le menu
uint8_t flagValid = false;  // Validation de la fonction dans le menu
uint8_t flagAffiche = false;
volatile uint8_t flagBMP = false;     // contact bumper (modifié par interruption)
uint8_t flagMenu = false;
volatile uint8_t flagArret = false;   // arrêt moteurs à effectuer (modifié par interruption)
volatile uint8_t flagBPMenu = false;  // appui BP Menu à traiter (modifié par interruption)
uint8_t flagInitBLE = false;          // Initialisation de la fonction BLE
uint8_t flagBLEconect = false;        // BLE est connecté
uint8_t flagLEDconnexion = false;     // LED bleue de connexion BLE à afficher
uint8_t angle = 0;                    // angle de rotation servo
uint8_t flagservo = false;            // sens de rotation servo

const uint16_t declTimerEch = 100;  // durée déclenchement timer (en ms)

volatile uint8_t fronts_CO_AVD = 0;  // Compteur de fronts du codeur
volatile uint8_t fronts_CO_ARD = 0;
volatile uint8_t fronts_CO_AVG = 0;
volatile uint8_t fronts_CO_ARG = 0;

volatile uint8_t compt_CO_AVD = 0;
volatile uint8_t compt_CO_ARD = 0;
volatile uint8_t compt_CO_ARG = 0;
volatile uint8_t compt_CO_AVG = 0;

unsigned long millisBLE = 0;
unsigned long millisSonar = 0;

char ligneCamera[8];              // message de la caméra en cours de réception
uint8_t longueurCamera = 0;       // nombre de caractères reçus dans ligneCamera
char ordreCamera = 0;             // dernier ordre complet, 0 s'il est déjà exécuté
unsigned long millisCamera = 0;   // date du dernier ordre reçu

Servo servomoteur;  // Nom du servo

TwoWire Wire3(I2C3_SDA, I2C3_SCL);  // Instanciations des contrôleurs I2C

SteamiDisplay ecran;  // écran de la carte : OLED 128 px (V1a/V1b) ou TFT 240 px (V1c)

Adafruit_NeoPixel strip(NbLED, StickLED, NEO_GRB + NEO_KHZ800);

PCF8574 pcf8574_0(0x38, &Wire3);  // (adresse IO exp., SDA, SCL) pour moteurs
PCF8574 pcf8574_1(0x39, &Wire3);  // (adresse IO exp., SDA, SCL) pour TOF + US

VL53L0X ToF1;
VL53L0X ToF2;
VL53L0X ToF3;
VL53L0X ToF4;
VL53L0X ToF5;
VL53L0X ToF6;

SteamiMCP23009E* mcp = nullptr;  // GPIO expander des boutons, partagé par la bibliothèque STeaMi

BLEService remoteService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");  // create service
BLEStringCharacteristic rxCharacteristic("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLEWrite, MAX_NB_CHAR);

STM32Timer ITimer(TIM1);  // Timer pour échantillonnage fourches optiques
STM32_ISR_Timer ISR_Timer;

SteamiAccelerometer accelero;  // ISM330DL sur le bus interne, en g
SteamiGyroscope gyro;          // ISM330DL sur le bus interne, en degrés par seconde

// ********************* interruptions *****************************

void comptage_CO_AVD() {
  fronts_CO_AVD++;  // On incrémente le compteur de fronts du codeur
}

void comptage_CO_ARD() {
  fronts_CO_ARD++;  // On incrémente le compteur de fronts du codeur
}

void comptage_CO_AVG() {
  fronts_CO_AVG++;  // On incrémente le compteur de fronts du codeur
}

void comptage_CO_ARG() {
  fronts_CO_ARG++;  // On incrémente le compteur de fronts du codeur
}

void TimerHandler() {
  ISR_Timer.run();
}

// Les ISR ne font que signaler l'événement : le traitement (arrêt moteurs,
// liaison série, servo...) est effectué dans loop() par gestion_interruptions()
void contactBMPD() {
  flagBMP = true;
  flagArret = true;
}

void contactBMPG() {
  flagBMP = true;
  flagArret = true;
}

void BPMenu() {
  flagBPMenu = true;
}

/* Interruptions SimpleTimer */
void echant() {
  compt_CO_ARD = fronts_CO_ARD;
  compt_CO_ARG = fronts_CO_ARG;
  compt_CO_AVD = fronts_CO_AVD;
  compt_CO_AVG = fronts_CO_AVG;
  fronts_CO_ARD = 0;  // Ràz compteurs de fronts
  fronts_CO_ARG = 0;
  fronts_CO_AVD = 0;
  fronts_CO_AVG = 0;
}

// ********************* écran *************************************

// Chaque écran du robot est une liste de lignes de texte centrées sur l'écran
// rond. La même fonction sert sur l'écran de 128 px (V1a/V1b) et sur celui de
// 240 px (V1c) : la hauteur des caractères et l'interligne suivent l'écran.
// La ligne numéro "selection" est écrite en noir dans une box blanche
// (-1 : aucune ligne sélectionnée).
void afficheLignes(const char* const lignes[], uint8_t nbLignes, int8_t selection) {
  const int16_t h = ecran.textHeight(1);  // hauteur d'une ligne de texte
  const int16_t pas = h + h / 2;          // interligne
  int16_t y = ecran.centerY() - (nbLignes * pas) / 2 + (pas - h) / 2;  // haut de la 1re ligne
  ecran.clear();
  for (uint8_t i = 0; i < nbLignes; i++) {
    const int16_t w = ecran.textWidth(lignes[i], 1);
    const int16_t x = ecran.centerX() - w / 2;
    if (i == selection) {
      ecran.rect(x - 2, y - 1, w + 4, h + 2, STEAMI_WHITE, true);  // dessin de la box
      ecran.text(lignes[i], x, y, STEAMI_BLACK, 1);                 // couleur texte noir
    } else {
      ecran.text(lignes[i], x, y, STEAMI_WHITE, 1);  // couleur texte blanc
    }
    y += pas;
  }
  ecran.show();
}

const char* etat(bool ok) {
  return ok ? "OK" : "KO";
}

// Vrai sur l'écran de 128 px (V1a/V1b) : 16 caractères par ligne au lieu de 30
bool petitEcran() {
  return ecran.width() < 200;
}

// ********************* setup *************************************

void setup() {
  Serial.begin(9600);
  // L'écran d'abord : sur V1c, son buffer (115 200 octets d'un seul bloc)
  // s'obtient plus facilement tant que la mémoire est encore libre.
  if (!ecran.begin()) {
    Serial.print("Ecran : ");
    Serial.println(ecran.error());
  }
  JacdacSerial.setHalfDuplex(); //activation de la com via le jacdac pour dire au code attention cette com fait les deux : RX et TX
  JacdacSerial.begin(115200); //et démarrage de la com à 115200 bauds.
  JacdacSerial.setTimeout(10); // timeout court (10 ms) : readStringUntil() ne bloque pas la boucle sur une trame incomplète
  affsetup();
  initialisation();
  stop();
  // Interruption sur contacts bumper
  attachInterrupt(digitalPinToInterrupt(BMPD), contactBMPD, FALLING);
  attachInterrupt(digitalPinToInterrupt(BMPG), contactBMPG, FALLING);
  // Interruption sur BP Menu
  attachInterrupt(digitalPinToInterrupt(BP_Menu), BPMenu, FALLING);
  // Interruptions sur fronts codeur
  attachInterrupt(digitalPinToInterrupt(CO_AVD), comptage_CO_AVD, FALLING);
  attachInterrupt(digitalPinToInterrupt(CO_ARD), comptage_CO_ARD, FALLING);
  attachInterrupt(digitalPinToInterrupt(CO_AVG), comptage_CO_AVG, FALLING);
  attachInterrupt(digitalPinToInterrupt(CO_ARG), comptage_CO_ARG, FALLING);
  if (ITimer.attachInterruptInterval(HW_TIMER_INTERVAL_MS * 1000, TimerHandler)) {
    Serial.print(F("Starting ITimer OK, millis() = "));
    Serial.println(millis());
  } else
    Serial.println(F("Can't set ITimer. Select another freq. or timer"));
  ISR_Timer.setInterval(declTimerEch, echant);
  flagDown = false;
  flagUp = false;
  flagValid = false;
  flagAffiche = false;
  flagBMP = false;
  flagMenu = false;
  flagArret = false;
  flagBPMenu = false;
  flagInitBLE = false;
  flagBLEconect = false;
  flagLEDconnexion = false;
  flagservo = false;
  angle = 90;
  servomoteur.attach(servomotor);  // on attache le servomoteur à sa broche
  servomoteur.write(angle);        // on positonne le servomoteur à 90 degrés
  delay(2000);
  servomoteur.detach();  // on détache le servomoteur
  posMenu = MENU_CAMERA;   // la caméra pilote le robot dès l'allumage
  flagValid = true;
  millisCamera = millis();
}

// ********************* loop *************************************

void loop() {
  gestion_interruptions();
  menu();
  gestion_IA();
}

// ********************* fonctions *************************************

//------- début de la fonction traitement des événements d'interruption -------
void gestion_interruptions() {
  if (flagArret) {  // contact bumper : arrêt des moteurs
    flagArret = false;
    stop();
  }
  if (flagBPMenu) {  // appui sur BP Menu : retour au menu principal
    flagBPMenu = false;
    stop();
    if (posMenu == 3) {  // si menu = sonar
#ifdef DEBUG
      Serial.println("Menu sonar");
#endif
      angle = 90;
      servomoteur.write(angle);  // on positonne le servomoteur à 90 degrés
      flagservo = false;
    }
    posMenu = 0;
    flagMenu = true;
    flagBMP = false;
    flagAffiche = false;
    flagValid = false;
  }
}
//------- fin de la fonction traitement des événements d'interruption -------

//-------------- début de la fonction affichage setup : ----------------
void affsetup() {
  const char* lignes[] = { "Robot IA 4x4", "", "GS Ingenierie" };
  afficheLignes(lignes, 3, -1);
#ifdef DEBUG
  Serial.println("Début setup");
#endif
}
//-------------- fin de la fonction affichage setup : --------------------

//------------------- début de la fonction initialisation ----------------
void initialisation() {
  uint8_t flagInit = true;
  uint8_t okExp0, okExp1;  // résultats affichés à l'écran
  uint8_t okTOF1, okTOF2, okTOF3, okTOF4, okTOF5, okTOF6;
  Wire3.begin();  // Initialisation du bus I2C externe
  // Bus I2C interne : la bibliothèque STeaMi l'initialise et partage ses composants
  accelero.begin();
  gyro.begin();
  // Gyroscope à ±2000 dps (104 Hz), comme l'ancien pilote ISM330DLCSensor : la bibliothèque STeaMi règle ±250 dps par défaut
  if (SteamiISM330DL* imu = Steami.ism330dl()) {
    imu->configureGyro(SteamiISM330DL::GyroOdr::HZ_104, SteamiISM330DL::GyroScale::DPS_2000);
  }
  mcp = Steami.mcp23009e();  // nullptr si le GPIO expander ne répond pas
  if (mcp != nullptr) {
    mcp->setup(MCP23009_BTN_UP, MCP23009_DIR_INPUT, MCP23009_PULLUP);
    mcp->setup(MCP23009_BTN_DOWN, MCP23009_DIR_INPUT, MCP23009_PULLUP);
    mcp->setup(MCP23009_BTN_LEFT, MCP23009_DIR_INPUT, MCP23009_PULLUP);
    mcp->setup(MCP23009_BTN_RIGHT, MCP23009_DIR_INPUT, MCP23009_PULLUP);
  }
  pinMode(ENA_ARD, OUTPUT);
  pinMode(ENB_AVD, OUTPUT);
  pinMode(ENA_AVG, OUTPUT);
  pinMode(ENB_ARG, OUTPUT);
  pinMode(CO_AVD, INPUT);
  pinMode(CO_ARD, INPUT);
  pinMode(CO_AVG, INPUT);
  pinMode(CO_ARG, INPUT);
  pinMode(LEDR, OUTPUT);
  pinMode(LEDG, OUTPUT);
  pinMode(LEDB, OUTPUT);
  pinMode(LEDBLE, OUTPUT);
  pinMode(echoUS, INPUT);        // la broche echo est initialisée en entree
  pcf8574_1.write(trigUS, LOW);  // (0V) sur la broche trig
  digitalWrite(LEDBLE, LOW);
  digitalWrite(LEDR, LOW);
  digitalWrite(LEDG, LOW);
  digitalWrite(LEDB, LOW);
  pinMode(BMPD, INPUT_PULLUP);
  pinMode(BMPG, INPUT_PULLUP);
  digitalWrite(ENB_AVD, LOW);
  digitalWrite(ENA_ARD, LOW);
  digitalWrite(ENA_AVG, LOW);
  digitalWrite(ENB_ARG, LOW);
#ifdef DEBUG
  Serial.print("Init I/O Exp. 0 : ");
#endif
  okExp0 = pcf8574_0.begin();
  if (okExp0) {
#ifdef DEBUG
    Serial.println("OK");
#endif
  } else {
    flagInit = false;
#ifdef DEBUG
    Serial.println("KO");
#endif
  }
#ifdef DEBUG
  Serial.print("Init I/O Exp. 1 : ");
#endif
  okExp1 = pcf8574_1.begin();
  if (okExp1) {
#ifdef DEBUG
    Serial.println("OK");
#endif
  } else {
    flagInit = false;
#ifdef DEBUG
    Serial.println("KO");
#endif
  }
  pcf8574_1.write(XTOF1, LOW);
  pcf8574_1.write(XTOF2, LOW);
  pcf8574_1.write(XTOF3, LOW);
  pcf8574_1.write(XTOF4, LOW);
  pcf8574_1.write(XTOF5, LOW);
  pcf8574_1.write(XTOF6, LOW);
  ToF1.setBus(&Wire3);
  ToF2.setBus(&Wire3);
  ToF3.setBus(&Wire3);
  ToF4.setBus(&Wire3);
  ToF5.setBus(&Wire3);
  ToF6.setBus(&Wire3);
  pcf8574_1.write(XTOF1, HIGH);
  ToF1.init(true);
  ToF1.setAddress((uint8_t)0x16);
  pcf8574_1.write(XTOF2, HIGH);
  ToF2.init(true);
  ToF2.setAddress((uint8_t)0x17);
  pcf8574_1.write(XTOF3, HIGH);
  ToF3.init(true);
  ToF3.setAddress((uint8_t)0x18);
  pcf8574_1.write(XTOF4, HIGH);
  ToF4.init(true);
  ToF4.setAddress((uint8_t)0x19);
  pcf8574_1.write(XTOF5, HIGH);
  ToF5.init(true);
  ToF5.setAddress((uint8_t)0x1A);
  pcf8574_1.write(XTOF6, HIGH);
  ToF6.init(true);
  ToF6.setAddress((uint8_t)0x1B);
#ifdef DEBUG
  Serial.print("Init TOF 1 : ");
#endif
  ToF1.setTimeout(500);
  okTOF1 = ToF1.init();
  if (okTOF1) {
    ToF1.startContinuous();
#ifdef DEBUG
    Serial.print("OK");
#endif
  } else {
    flagInit = false;
#ifdef DEBUG
    Serial.print("KO");
#endif
  }
#ifdef DEBUG
  Serial.print("   |   Init TOF 2 : ");
#endif
  ToF2.setTimeout(500);
  okTOF2 = ToF2.init();
  if (okTOF2) {
    ToF2.startContinuous();
#ifdef DEBUG
    Serial.print("OK");
#endif
  } else {
    flagInit = false;
#ifdef DEBUG
    Serial.print("KO");
#endif
  }
#ifdef DEBUG
  Serial.print("   |   Init TOF 3 : ");
#endif
  ToF3.setTimeout(500);
  okTOF3 = ToF3.init();
  if (okTOF3) {
    ToF3.startContinuous();
#ifdef DEBUG
    Serial.print("OK");
#endif
  } else {
    flagInit = false;
#ifdef DEBUG
    Serial.print("KO");
#endif
  }
#ifdef DEBUG
  Serial.print("   |   Init TOF 4 : ");
#endif
  ToF4.setTimeout(500);
  okTOF4 = ToF4.init();
  if (okTOF4) {
    ToF4.startContinuous();
#ifdef DEBUG
    Serial.print("OK");
#endif
  } else {
    flagInit = false;
#ifdef DEBUG
    Serial.print("KO");
#endif
  }
#ifdef DEBUG
  Serial.print("   |   Init TOF 5 : ");
#endif
  ToF5.setTimeout(500);
  okTOF5 = ToF5.init();
  if (okTOF5) {
    ToF5.startContinuous();
#ifdef DEBUG
    Serial.print("OK");
#endif
  } else {
    flagInit = false;
#ifdef DEBUG
    Serial.print("KO");
#endif
  }
#ifdef DEBUG
  Serial.print("   |   Init TOF 6 : ");
#endif
  ToF6.setTimeout(500);
  okTOF6 = ToF6.init();
  if (okTOF6) {
    ToF6.startContinuous();
#ifdef DEBUG
    Serial.println("OK");
#endif
  } else {
    flagInit = false;
#ifdef DEBUG
    Serial.println("KO");
#endif
  }
  // Sur l'écran de 128 px (V1a/V1b : 16 caractères par ligne), les lignes sont raccourcies
  const bool petit = petitEcran();
  char ligne1[24], ligne2[24], ligne3[24], ligne4[24], ligne5[24];
  snprintf(ligne1, sizeof ligne1, petit ? "Exp. 0 : %s" : "Init I/O Exp. 0 : %s", etat(okExp0));
  snprintf(ligne2, sizeof ligne2, petit ? "Exp. 1 : %s" : "Init I/O Exp. 1 : %s", etat(okExp1));
  snprintf(ligne3, sizeof ligne3, petit ? "TOF1:%s  2:%s" : "TOF1 : %s  2 : %s", etat(okTOF1), etat(okTOF2));
  snprintf(ligne4, sizeof ligne4, petit ? "TOF3:%s  4:%s" : "TOF3 : %s  4 : %s", etat(okTOF3), etat(okTOF4));
  snprintf(ligne5, sizeof ligne5, petit ? "TOF5:%s  6:%s" : "TOF5 : %s  6 : %s", etat(okTOF5), etat(okTOF6));
  const char* lignes[] = { "Initialisation", ligne1, ligne2, ligne3, ligne4, ligne5 };
  afficheLignes(lignes, 6, -1);
  strip.begin();            // initialisation Stick Leds
  strip.show();             // on éteind toutes les LEDs
  strip.setBrightness(50);  // éclairement 20% (max = 255)
  rainbow(2);
  strip.clear();  // on éteind toutes les LEDs
  if (flagInit) {
    strip.setPixelColor(0, strip.Color(0, 150, 0));  // LEDs 1 = verte
    strip.setPixelColor(7, strip.Color(0, 150, 0));  // LEDs 8 = verte
    strip.show();                                    // affichage LEDs
  } else {
    strip.clear();                                   // on éteind toutes les LEDs
    strip.setPixelColor(0, strip.Color(150, 0, 0));  // LEDs 1 = rouge
    strip.setPixelColor(7, strip.Color(150, 0, 0));  // LEDs 8 = rouge
    strip.show();                                    // affichage LEDs
   //while (1) EN COMMENTAIRE POUR LE MOMENT POUR ENLEVER LE PB D4INIT
      ;
  }
}
//-------------- fin de la fonction initialisation -----------------

// ------- début de la fonction effet arc en ciel sur le stick de LEDs -----

void rainbow(int wait) {
  for (long firstPixelHue = 0; firstPixelHue < 5 * 65536; firstPixelHue += 256) {
    for (int i = 0; i < strip.numPixels(); i++) {
      int pixelHue = firstPixelHue + (i * 65536L / strip.numPixels());
      strip.setPixelColor(i, strip.gamma32(strip.ColorHSV(pixelHue)));
    }
    strip.show();  // affichage LEDs
    delay(wait);   // pause
  }
}
// ------- fin de la fonction effet arc en ciel sur le stick de LEDs  : -----

// ----------- début des fonctions d'affichage du Menu ---------
// Le menu principal, avec la fonction numéro "selection" dans une box
void afficheMenu(int8_t selection) {
  const char* fonctions[] = { "BLE", "Deplacement", "TOF", "Sonar", "IMU", "Camera" };
  afficheLignes(fonctions, 6, selection);
}

// Niveau d'un bouton du D-PAD (LOW = appuyé) ; HIGH si le GPIO expander ne répond pas
uint8_t niveauBouton(uint8_t bouton) {
  if (mcp == nullptr) return HIGH;
  return mcp->getLevel(bouton);
}
// ----------- fin des fonctions d'affichage du Menu ---------

// ----------- début de la fonction Menu ---------
void menu() {
  // #ifdef DEBUG
  //   Serial.print("position Menu = ");
  //   Serial.println(posMenu);
  // #endif
  uint8_t up = niveauBouton(MCP23009_BTN_UP);
  if (!up) flagUp = true;
  uint8_t down = niveauBouton(MCP23009_BTN_DOWN);
  if (!down) flagDown = true;
  uint8_t left = niveauBouton(MCP23009_BTN_LEFT);
  if (!left) flagValid = true;  // validation de la fonction dans le menu
  uint8_t right = niveauBouton(MCP23009_BTN_RIGHT);
  if (!right) flagValid = true;  // validation de la fonction dans le menu
  if (flagUp) {
    posMenu--;
    flagUp = false;
    quitterFonction();
  }
  if (flagDown) {
    posMenu++;
    flagDown = false;
    quitterFonction();
  }
  switch (posMenu) {
    case 0:
      if (flagValid) {
        if (!flagInitBLE) {
          Serial.println("Init BLE");
          initBLE();
          flagInitBLE = true;
        }
        BLE.poll();
        unsigned long nowMillis = millis();
        if (nowMillis - millisBLE > 4000) {  // tempo connexion BLE 4s
          if (flagBLEconect && flagLEDconnexion) digitalWrite(LEDB, HIGH);
        }
      }
      if (flagMenu) flagAffiche = false;
      if (!flagAffiche) {
        afficheMenu(0);  // menu avec la fonction 0 dans la box
        flagAffiche = true;
        flagMenu = false;
      }
      break;
    case 1:
      if (flagValid) {
        deplacement();
#ifdef DEBUG
        Serial.println("deplacement");
#endif
      }
      if (!flagAffiche) {
        afficheMenu(1);  // menu avec la fonction 1 dans la box
        flagAffiche = true;
      }
      break;
    case 2:
      if (flagValid) {
        mesureTOF();
#ifdef DEBUG
        Serial.println("TOF");
#endif
      }
      if (!flagAffiche) {
        afficheMenu(2);  // menu avec la fonction 2 dans la box
        flagAffiche = true;
      }
      break;
    case 3:
      if (flagValid) {
#ifdef DEBUG
        Serial.println("sonar");
#endif
        sonar();
      }
      if (!flagAffiche) {
        afficheMenu(3);  // menu avec la fonction 3 dans la box
        flagAffiche = true;
      }
      break;
    case 4:
      if (flagValid) {
        IMU();
#ifdef DEBUG
        Serial.println("IMU");
#endif
      }
      if (!flagAffiche) {
        afficheMenu(4);  // menu avec la fonction 4 dans la box
        flagAffiche = true;
      }
      break;
    case MENU_CAMERA:  // le pilotage est dans gestion_IA()
      if (!flagAffiche) {
        afficheMenu(MENU_CAMERA);
        flagAffiche = true;
      }
      break;
    default:
      if (posMenu == MENU_CAMERA + 1) {
        posMenu = 0;
        flagAffiche = false;
      }
      if (posMenu == 255) {
        posMenu = MENU_CAMERA;
        flagAffiche = false;
      }
      break;
  }
  delay(150);
}

// Changement de ligne dans le menu : la fonction en cours s'arrête, la suivante
// attend d'être validée. Sinon, le robot continuerait seul sur son dernier ordre.
void quitterFonction() {
  if (flagValid) stop();
  flagValid = false;
  flagAffiche = false;
}
// ----------- fin de la fonction Menu ---------

//--------------- début de la fonction deplacement : ----------------
void deplacement() {
  if (!flagBMP) avant(150);
  affCO();
  // unsigned long nowMillis = millis();
  // if (nowMillis - millisAvant > 20000) {  // tempo 10s
  //   stop();
  //   delay(1000);
  //   arriere(100);
  //   delay(3000);
  //   stop();
  //   delay(1000);
  //   millisAvant = millis();
  // }
}
//--------------- fin de la fonction deplacement : ----------------

//------------------- début de la fonction marche avant : -----------------
void avant(uint8_t vitesse) {
  Serial.println("Marche avant");
#ifdef Moteur_AVD
  pcf8574_0.write(IN3_AVD, LOW);
  pcf8574_0.write(IN4_AVD, HIGH);
  analogWrite(ENB_AVD, vitesse);
#endif
#ifdef Moteur_ARD
  pcf8574_0.write(IN1_ARD, LOW);
  pcf8574_0.write(IN2_ARD, HIGH);
  analogWrite(ENA_ARD, vitesse);
#endif
#ifdef Moteur_AVG
  pcf8574_0.write(IN1_AVG, LOW);
  pcf8574_0.write(IN2_AVG, HIGH);
  analogWrite(ENA_AVG, vitesse);
#endif
#ifdef Moteur_ARG
  pcf8574_0.write(IN3_ARG, LOW);
  pcf8574_0.write(IN4_ARG, HIGH);
  analogWrite(ENB_ARG, vitesse);
#endif
}
//------------------- fin de la fonction marche avant : -----------------

//------------------- début de la fonction marche arriere : -----------------
void arriere(uint8_t vitesse) {
  Serial.println("Marche arrière");
#ifdef Moteur_AVD
  pcf8574_0.write(IN3_AVD, HIGH);
  pcf8574_0.write(IN4_AVD, LOW);
  analogWrite(ENB_AVD, vitesse);
#endif
#ifdef Moteur_ARD
  pcf8574_0.write(IN1_ARD, HIGH);
  pcf8574_0.write(IN2_ARD, LOW);
  analogWrite(ENA_ARD, vitesse);
#endif
#ifdef Moteur_AVG
  pcf8574_0.write(IN1_AVG, HIGH);
  pcf8574_0.write(IN2_AVG, LOW);
  analogWrite(ENA_AVG, vitesse);
#endif
#ifdef Moteur_ARG
  pcf8574_0.write(IN3_ARG, HIGH);
  pcf8574_0.write(IN4_ARG, LOW);
  analogWrite(ENB_ARG, vitesse);
#endif
}
//------------------- fin de la fonction marche arriere : -----------------

//---------- debut des fonctions sens des déplacement --------------
void trans_gauche(byte vitesse) {
  pcf8574_0.write(IN3_AVD, LOW);  // sens avant
  pcf8574_0.write(IN4_AVD, HIGH);
  analogWrite(ENB_AVD, vitesse);
  pcf8574_0.write(IN1_ARD, HIGH);  // sens arriere
  pcf8574_0.write(IN2_ARD, LOW);
  analogWrite(ENA_ARD, vitesse);
  pcf8574_0.write(IN3_ARG, LOW);  // sens avant
  pcf8574_0.write(IN4_ARG, HIGH);
  analogWrite(ENB_ARG, vitesse);
  pcf8574_0.write(IN1_AVG, HIGH);  // sens arriere
  pcf8574_0.write(IN2_AVG, LOW);
  analogWrite(ENA_AVG, vitesse);
}

void trans_droite(byte vitesse) {
  pcf8574_0.write(IN3_AVD, HIGH);  // sens arriere
  pcf8574_0.write(IN4_AVD, LOW);
  analogWrite(ENB_AVD, vitesse);
  pcf8574_0.write(IN1_ARD, LOW);  // sens avant
  pcf8574_0.write(IN2_ARD, HIGH);
  analogWrite(ENA_ARD, vitesse);
  pcf8574_0.write(IN3_ARG, HIGH);  // sens arriere
  pcf8574_0.write(IN4_ARG, LOW);
  analogWrite(ENB_ARG, vitesse);
  pcf8574_0.write(IN1_AVG, LOW);  // sens avant
  pcf8574_0.write(IN2_AVG, HIGH);
  analogWrite(ENA_AVG, vitesse);
}

void rot_droite(byte vitesse) {
  pcf8574_0.write(IN3_AVD, HIGH);  // sens arriere
  pcf8574_0.write(IN4_AVD, LOW);
  analogWrite(ENB_AVD, vitesse);
  pcf8574_0.write(IN1_ARD, HIGH);  // sens arriere
  pcf8574_0.write(IN2_ARD, LOW);
  analogWrite(ENA_ARD, vitesse);
  pcf8574_0.write(IN3_ARG, LOW);  // sens avant
  pcf8574_0.write(IN4_ARG, HIGH);
  analogWrite(ENB_ARG, vitesse);
  pcf8574_0.write(IN1_AVG, LOW);  // sens avant
  pcf8574_0.write(IN2_AVG, HIGH);
  analogWrite(ENA_AVG, vitesse);
}

void rot_gauche(byte vitesse) {
  pcf8574_0.write(IN3_AVD, LOW);  // sens avant
  pcf8574_0.write(IN4_AVD, HIGH);
  analogWrite(ENB_AVD, vitesse);
  pcf8574_0.write(IN1_ARD, LOW);  // sens avant
  pcf8574_0.write(IN2_ARD, HIGH);
  analogWrite(ENA_ARD, vitesse);
  pcf8574_0.write(IN3_ARG, HIGH);  // sens arriere
  pcf8574_0.write(IN4_ARG, LOW);
  analogWrite(ENB_ARG, vitesse);
  pcf8574_0.write(IN1_AVG, HIGH);  // sens arriere
  pcf8574_0.write(IN2_AVG, LOW);
  analogWrite(ENA_AVG, vitesse);
}

void diagav_gauche(byte vitesse) {
  pcf8574_0.write(IN3_AVD, LOW);  // sens avant
  pcf8574_0.write(IN4_AVD, HIGH);
  analogWrite(ENB_AVD, vitesse);
  pcf8574_0.write(IN1_ARD, LOW);
  pcf8574_0.write(IN2_ARD, LOW);
  digitalWrite(ENA_ARD, LOW);
  pcf8574_0.write(IN3_ARG, LOW);  // sens avant
  pcf8574_0.write(IN4_ARG, HIGH);
  analogWrite(ENB_ARG, vitesse);
  pcf8574_0.write(IN1_AVG, LOW);
  pcf8574_0.write(IN2_AVG, LOW);
  digitalWrite(ENA_AVG, LOW);
}

void diagav_droite(byte vitesse) {
  pcf8574_0.write(IN3_AVD, LOW);
  pcf8574_0.write(IN4_AVD, LOW);
  digitalWrite(ENB_AVD, LOW);
  pcf8574_0.write(IN1_ARD, LOW);  // sens avant
  pcf8574_0.write(IN2_ARD, HIGH);
  analogWrite(ENA_ARD, vitesse);
  pcf8574_0.write(IN3_ARG, LOW);
  pcf8574_0.write(IN4_ARG, LOW);
  digitalWrite(ENB_ARG, LOW);
  pcf8574_0.write(IN1_AVG, LOW);  // sens avant
  pcf8574_0.write(IN2_AVG, HIGH);
  analogWrite(ENA_AVG, vitesse);
}

void diagar_droite(byte vitesse) {
  pcf8574_0.write(IN3_AVD, HIGH);  // sens arriere
  pcf8574_0.write(IN4_AVD, LOW);
  analogWrite(ENB_AVD, vitesse);
  pcf8574_0.write(IN1_ARD, LOW);
  pcf8574_0.write(IN2_ARD, LOW);
  digitalWrite(ENA_ARD, LOW);
  pcf8574_0.write(IN3_ARG, HIGH);  // sens arriere
  pcf8574_0.write(IN4_ARG, LOW);
  analogWrite(ENB_ARG, vitesse);
  pcf8574_0.write(IN1_AVG, LOW);
  pcf8574_0.write(IN2_AVG, LOW);
  digitalWrite(ENA_AVG, LOW);
}

void diagar_gauche(byte vitesse) {
  pcf8574_0.write(IN3_AVD, LOW);
  pcf8574_0.write(IN4_AVD, LOW);
  digitalWrite(ENB_AVD, LOW);
  pcf8574_0.write(IN1_ARD, HIGH);  // sens arriere
  pcf8574_0.write(IN2_ARD, LOW);
  analogWrite(ENA_ARD, vitesse);
  pcf8574_0.write(IN3_ARG, LOW);
  pcf8574_0.write(IN4_ARG, LOW);
  digitalWrite(ENB_ARG, LOW);
  pcf8574_0.write(IN1_AVG, HIGH);  // sens arriere
  pcf8574_0.write(IN2_AVG, LOW);
  analogWrite(ENA_AVG, vitesse);
}
//---------- fin des fonctions sens des déplacement --------------

//------------------- début de la fonction stop : -----------------
void stop() {
  Serial.println("Stop");
#ifdef Moteur_AVD
  pcf8574_0.write(IN3_AVD, LOW);
  pcf8574_0.write(IN4_AVD, LOW);
  digitalWrite(ENB_AVD, LOW);
#endif
#ifdef Moteur_ARD
  pcf8574_0.write(IN1_ARD, LOW);
  pcf8574_0.write(IN2_ARD, LOW);
  digitalWrite(ENA_ARD, LOW);
#endif
#ifdef Moteur_AVG
  pcf8574_0.write(IN1_AVG, LOW);
  pcf8574_0.write(IN2_AVG, LOW);
  digitalWrite(ENA_AVG, LOW);
#endif
#ifdef Moteur_ARG
  pcf8574_0.write(IN3_ARG, LOW);
  pcf8574_0.write(IN4_ARG, LOW);
  digitalWrite(ENB_ARG, LOW);
#endif
}
//------------------- fin de la fonction stop : -----------------

//-------------- début de la fonction affichage codeurs  : ---------
void affCO() {
  Serial.print("Codeur AVD : ");
  Serial.print(compt_CO_AVD);
  Serial.print("   |   Codeur ARD : ");
  Serial.print(compt_CO_ARD);
  Serial.print("   |   Codeur AVG : ");
  Serial.print(compt_CO_AVG);
  Serial.print("   |   Codeur ARG : ");
  Serial.println(compt_CO_ARG);
  char ligne1[16], ligne2[16], ligne3[16], ligne4[16];
  snprintf(ligne1, sizeof ligne1, "CO AVD = %u", compt_CO_AVD);
  snprintf(ligne2, sizeof ligne2, "CO ARD = %u", compt_CO_ARD);
  snprintf(ligne3, sizeof ligne3, "CO AVG = %u", compt_CO_AVG);
  snprintf(ligne4, sizeof ligne4, "CO ARG = %u", compt_CO_ARG);
  const char* lignes[] = { ligne1, ligne2, ligne3, ligne4 };
  afficheLignes(lignes, 4, -1);
}
//--------------- fin de la fonction affichage codeurs  : ---------

//--------------- début de la fonction mesure TOFs : ----------------
// Une ligne de l'écran TOF : "TOF Av. D : 123 mm" ; ">2000" au-delà de 2000 mm
// si "limite" est vrai, "TIMEOUT" à la place de la mesure si le TOF n'a pas répondu.
// Sur l'écran de 128 px (V1a/V1b), la ligne perd "TOF " et " mm" : "Av. D : 123".
void ligneTOF(char* ligne, size_t taille, const char* nom, uint16_t mesure, bool limite, bool timeout) {
  const char* unite = " mm";
  if (petitEcran()) {
    nom += 4;  // "TOF Av. D" -> "Av. D"
    unite = "";
  }
  if (timeout) {
    snprintf(ligne, taille, "%s : TIMEOUT", nom);
  } else if (limite && mesure > 2000) {
    snprintf(ligne, taille, "%s : >2000%s", nom, unite);
  } else {
    snprintf(ligne, taille, "%s : %u%s", nom, mesure, unite);
  }
}

// Mesure moins la correction du capteur, ou 0 pour un obstacle plus proche que la
// correction : la soustraction passerait sous zéro et donnerait environ 65 000 mm.
uint16_t corrigeTOF(uint16_t mesure, uint16_t correction) {
  return mesure > correction ? mesure - correction : 0;
}

void mesureTOF() {
  char ligne1[24], ligne2[24], ligne3[24], ligne4[24], ligne5[24], ligne6[24];
  char* lignesTOF[] = { ligne1, ligne2, ligne3, ligne4, ligne5, ligne6 };
  bool timeout;
  uint16_t mesTOF1 = corrigeTOF(ToF1.readRangeContinuousMillimeters(), CorrectionVideD);
#ifdef DEBUG
  Serial.print("TOF Vide D = ");
  Serial.print(mesTOF1);
  Serial.print(" mm");
#endif
  timeout = ToF1.timeoutOccurred();
  ligneTOF(lignesTOF[0], sizeof ligne1, "TOF Vide D", mesTOF1, false, timeout);
  if (timeout) {
#ifdef DEBUG
    Serial.println(" TIMEOUT");
#endif
  }
  uint16_t mesTOF2 = corrigeTOF(ToF2.readRangeContinuousMillimeters(), CorrectionVideG);
#ifdef DEBUG
  Serial.print("   |   TOF Vide G = ");
  Serial.print(mesTOF2);
  Serial.print(" mm");
#endif
  timeout = ToF2.timeoutOccurred();
  ligneTOF(lignesTOF[1], sizeof ligne1, "TOF Vide G", mesTOF2, false, timeout);
  if (timeout) {
#ifdef DEBUG
    Serial.println(" TIMEOUT");
#endif
  }
  uint16_t mesTOF3 = corrigeTOF(ToF3.readRangeContinuousMillimeters(), CorrectionAvD);
#ifdef DEBUG
  Serial.print("   |   TOF Av.  D = ");
  Serial.print(mesTOF3);
  Serial.print(" mm");
#endif
  timeout = ToF3.timeoutOccurred();
  ligneTOF(lignesTOF[2], sizeof ligne1, "TOF Av. D", mesTOF3, true, timeout);
  if (timeout) {
#ifdef DEBUG
    Serial.println(" TIMEOUT");
#endif
  }
  uint16_t mesTOF4 = corrigeTOF(ToF4.readRangeContinuousMillimeters(), CorrectionAvG);
#ifdef DEBUG
  Serial.print("   |   TOF Av.  G = ");
  Serial.print(mesTOF4);
  Serial.print(" mm");
#endif
  timeout = ToF4.timeoutOccurred();
  ligneTOF(lignesTOF[3], sizeof ligne1, "TOF Av. G", mesTOF4, true, timeout);
  if (timeout) {
#ifdef DEBUG
    Serial.println(" TIMEOUT");
#endif
  }
  uint16_t mesTOF5 = corrigeTOF(ToF5.readRangeContinuousMillimeters(), CorrectionArrD);
#ifdef DEBUG
  Serial.print("   |   TOF Arr  D = ");
  Serial.print(mesTOF5);
  Serial.print(" mm");
#endif
  timeout = ToF5.timeoutOccurred();
  ligneTOF(lignesTOF[4], sizeof ligne1, "TOF Arr D", mesTOF5, true, timeout);
  if (timeout) {
#ifdef DEBUG
    Serial.println(" TIMEOUT");
#endif
  }
  uint16_t mesTOF6 = corrigeTOF(ToF6.readRangeContinuousMillimeters(), CorrectionArrG);
#ifdef DEBUG
  Serial.print("   |   TOF Arr  G = ");
  Serial.print(mesTOF6);
  Serial.println(" mm");
#endif
  timeout = ToF6.timeoutOccurred();
  ligneTOF(lignesTOF[5], sizeof ligne1, "TOF Arr G", mesTOF6, true, timeout);
  if (timeout) {
#ifdef DEBUG
    Serial.println(" TIMEOUT");
#endif
  }
  delay(200);
  afficheLignes(lignesTOF, 6, -1);
}
//------------------ fin de la fonction mesure TOFs : ---------------------

//--------------- début de la fonction sonar : ----------------
void sonar() {
  servomoteur.attach(servomotor);
  unsigned long nowMillis = millis();
  if (nowMillis - millisSonar > 500) {  // mesure toutes les 0.5s
    millisSonar = millis();
    mesureUS(angle);
    if (!flagservo) {
      if (angle < 180) angle = angle + 10;
      if (angle == 180) flagservo = true;
    } else {
      if (angle > 0) angle = angle - 10;
      if (angle == 0) flagservo = false;
    }
  }
}

void mesureUS(uint8_t angle) {
  servomoteur.write(angle);
  pcf8574_1.write(trigUS, HIGH);              // met 1 sur la broche trig
  delayMicroseconds(10);                      // attente pendant 10 µs
  pcf8574_1.write(trigUS, LOW);               // met 0 sur la broche trig.
  long lecture_echo = pulseIn(echoUS, HIGH);  // durée du 1 sur  echo (en µs)
  long distance = lecture_echo * 0.034 / 2;   // C = 0.034 cm/μs (AR => /2)
#ifdef DEBUG
  Serial.print("Angle = ");
  Serial.print(angle);
  Serial.print("°   ");
  Serial.print("Mesure US = ");
  Serial.print(lecture_echo);
  Serial.print("µs => ");
  Serial.print(distance);
  Serial.println("cm");
#endif
  char ligneAngle[24], ligneUS[24];
  snprintf(ligneAngle, sizeof ligneAngle, "Angle = %u deg.", angle);
  snprintf(ligneUS, sizeof ligneUS, "US = %ld cm", distance);
  const char* lignes[] = { "Sonar", "", ligneAngle, ligneUS };
  afficheLignes(lignes, 4, -1);
}

//--------------- fin de la fonction sonar : ----------------

//--------------- début de la fonction IMU : ----------------
// Une ligne de l'écran IMU : la valeur en millièmes (mg ou mdps), "--" si l'IMU ne répond pas
void ligneIMU(char* ligne, size_t taille, const char* nom, float valeur) {
  if (isnan(valeur)) {
    snprintf(ligne, taille, "%s = --", nom);
  } else {
    snprintf(ligne, taille, "%s = %ld", nom, (long)lroundf(valeur * 1000.0f));
  }
}

void IMU() {
#ifdef DEBUG
  Serial.println("IMU");
#endif
  const SteamiVector accelerometer = accelero.read();  // en g
  const SteamiVector gyroscope = gyro.read();          // en degrés par seconde
  char accX[20], accY[20], accZ[20], gyrX[20], gyrY[20], gyrZ[20];
  ligneIMU(accX, sizeof accX, "Acc(x)", accelerometer.x);  // en mg
  ligneIMU(accY, sizeof accY, "Acc(y)", accelerometer.y);
  ligneIMU(accZ, sizeof accZ, "Acc(z)", accelerometer.z);
  ligneIMU(gyrX, sizeof gyrX, "Gyr(x)", gyroscope.x);  // en mdps
  ligneIMU(gyrY, sizeof gyrY, "Gyr(y)", gyroscope.y);
  ligneIMU(gyrZ, sizeof gyrZ, "Gyr(z)", gyroscope.z);
  const char* lignes[] = { accX, accY, accZ, "", gyrX, gyrY, gyrZ };
  afficheLignes(lignes, 7, -1);
#ifdef DEBUG
  Serial.print(accX);
  Serial.print("  |  ");
  Serial.print(accY);
  Serial.print("  |  ");
  Serial.println(accZ);
  Serial.print(gyrX);
  Serial.print("  |  ");
  Serial.print(gyrY);
  Serial.print("  |  ");
  Serial.println(gyrZ);
#endif
}
//--------------- fin de la fonction IMU : ----------------


//----------------------- début des fonctions BLE  : ---------------------

void initBLE() {
  if (BLE.begin()) {
    BLE.setLocalName("Robot_IA_4x4");
    BLE.setAdvertisedService(remoteService);
    remoteService.addCharacteristic(rxCharacteristic);
    BLE.addService(remoteService);
    BLE.setEventHandler(BLEConnected, blePeripheralConnectHandler);
    BLE.setEventHandler(BLEDisconnected, blePeripheralDisconnectHandler);
    rxCharacteristic.setEventHandler(BLEWritten, rxCharacteristicWritten);
    rxCharacteristic.setValue("");
    BLE.advertise();
    const char* lignes[] = { "BLE", "Attente", "connexion" };
    afficheLignes(lignes, 3, -1);
  } else {
    // Sur V1c, BLE.begin() échoue si la pile radio du second cœur n'est pas installée
    const char* lignes[] = { "BLE   : KO" };
    afficheLignes(lignes, 1, -1);
  }
}

void blePeripheralConnectHandler(BLEDevice central) {
  // central connected event handler
  digitalWrite(LEDBLE, HIGH);
  millisBLE = millis();
  flagBLEconect = true;
  flagLEDconnexion = true;
  const char* lignes[] = { "BLE", "Connexion OK" };
  afficheLignes(lignes, 2, -1);
#ifdef DEBUG
  Serial.print("Connected event, central MAC : ");
  Serial.println(central.address());
#endif
}

void blePeripheralDisconnectHandler(BLEDevice central) {
  // central disconnected event handler
  digitalWrite(LEDBLE, LOW);
  digitalWrite(LEDB, LOW);
  flagBLEconect = false;
  flagLEDconnexion = false;
  const char* lignes[] = { "BLE", "Attente", "connexion" };
  afficheLignes(lignes, 3, -1);
#ifdef DEBUG
  Serial.print("Disconnected event, central MAC : ");
  Serial.println(central.address());
#endif
}

void rxCharacteristicWritten(BLEDevice central, BLECharacteristic characteristic) {
  // central wrote new value to characteristic
  // trame attendue : "[canal:]valeur1,valeur2,"
  int debut = 0;
  char canal = '0';
#ifdef DEBUG
  Serial.print("Characteristic event, written :   ");
#endif
  String reception = rxCharacteristic.value();
  if (reception.length() >= 2 && reception[1] == ':') {
#ifdef DEBUG
    Serial.print("canal : ");
    Serial.print(reception[0]);
    Serial.print("  |   ");
#endif
    canal = reception[0];
    debut = 2;
  }
  int virgule1 = reception.indexOf(',', debut);
  int virgule2 = (virgule1 < 0) ? -1 : reception.indexOf(',', virgule1 + 1);
  if (virgule2 < 0) {  // trame malformée (séparateur manquant) : ignorée
#ifdef DEBUG
    Serial.println("trame invalide");
#endif
    return;
  }
  String rec1 = reception.substring(debut, virgule1 + 1);         // valeur 1 (avec la virgule)
  String rec2 = reception.substring(virgule1 + 1, virgule2 + 1);  // valeur 2 (avec la virgule)
  int valrec2 = rec2.toInt();  // conversion de la chaîne de carctres en entier
  int valrec1 = rec1.toInt();
  int valrec = abs(valrec2);  // valeur absolue
  int valPwm = map(valrec, 0, 99, 0, 255);
#ifdef DEBUG
  Serial.print("rec1 = (");
  Serial.print(rec1);
  Serial.print(")");
  Serial.print("   |   rec2 = (");
  Serial.print(rec2);
  Serial.print(")  = ");
  Serial.print(valrec2);
#endif
  if (rec1 == "0," && rec2 == "0,") {  // commande stop
    stop();
    digitalWrite(LEDR, LOW);
    digitalWrite(LEDG, LOW);
    digitalWrite(LEDB, LOW);
    flagLEDconnexion = false;
#ifdef DEBUG
    Serial.println("  =>  LED Stop");
#endif
  } else {
    if (rec1 == "0," && (valrec2 > 0)) {  // commande marche avant
      avant(valPwm);
      digitalWrite(LEDG, HIGH);
      digitalWrite(LEDR, LOW);
      digitalWrite(LEDB, LOW);
      flagLEDconnexion = false;
#ifdef DEBUG
      Serial.println("  =>  LED Verte");
#endif
    }
    if (rec1 == "0," && (valrec2 < 0)) {  // commande marche arrière
      arriere(valPwm);
      digitalWrite(LEDR, HIGH);
      digitalWrite(LEDG, LOW);
      digitalWrite(LEDB, LOW);
      flagLEDconnexion = false;
#ifdef DEBUG
      Serial.println("  =>  LED Rouge");
#endif
    }
    if (-valrec1 == valrec2) {  // commande gauche
      digitalWrite(LEDB, LOW);
      flagLEDconnexion = false;
      switch (canal) {
        case '0':
          rot_gauche(valPwm);
          break;
        case '1':
          trans_gauche(valPwm);
          break;
        case '2':
          diagav_gauche(valPwm);
          break;
        case '3':
          diagar_gauche(valPwm);
          break;
      }
#ifdef DEBUG
      Serial.println("  =>  Gauche");
#endif
    }
    if (valrec1 == valrec2) {  // commande droite
      digitalWrite(LEDB, LOW);
      flagLEDconnexion = false;
      switch (canal) {
        case '0':
          rot_droite(valPwm);
          break;
        case '1':
          trans_droite(valPwm);
          break;
        case '2':
          diagav_droite(valPwm);
          break;
        case '3':
          diagar_droite(valPwm);
          break;
      }
#ifdef DEBUG
      Serial.println("  =>  Droite");
#endif
    }
  }
}
//----------------------- fin des fonctions BLE  ---------------------

//------------------- début de la fonction gestion IA : -----------------

// Vide la file du port série et garde le dernier ordre complet : la caméra envoie
// plus de 40 messages par seconde, bien plus que la boucle n'en exécute.
void lire_camera() {
  while (JacdacSerial.available()) {
    char c = JacdacSerial.read();
    if (c != '\n') {
      if (longueurCamera < sizeof ligneCamera) ligneCamera[longueurCamera++] = c;
      continue;
    }
    // Un ordre est une seule lettre : le reste est un message abîmé, ignoré
    if (longueurCamera == 1) {
      ordreCamera = ligneCamera[0];
      millisCamera = millis();
    }
    longueurCamera = 0;
  }
}

void eteindre_LEDs() {
  digitalWrite(LEDR, LOW);
  digitalWrite(LEDG, LOW);
  digitalWrite(LEDB, LOW);
  strip.clear();
}

void gestion_IA() {
  // On écoute toujours le câble relié à la caméra OpenMV : un ordre reçu pendant
  // une autre fonction du menu est oublié, au lieu d'être exécuté plus tard.
  lire_camera();
  char ordre = ordreCamera;
  ordreCamera = 0;

  // La caméra ne pilote le robot que dans le mode "Camera" du menu. Après un appui
  // sur Menu, il faut le choisir de nouveau.
  if (posMenu != MENU_CAMERA || !flagValid) return;

  // 0. Sécurité anti-crash : Si le robot tape un mur (bumper), on bloque tout
  // même si la caméra dit d'avancer.
  if (flagBMP) {
    stop();
    return;
  }

  // La caméra ne répond plus (câble débranché, programme arrêté) : on s'arrête
  if (millis() - millisCamera > SILENCE_CAMERA_MS) {
    stop();
    eteindre_LEDs();
    strip.show();
    return;
  }

  if (ordre == 0) return;  // rien de nouveau

  // 1. On éteint les LEDs par défaut avant d'appliquer le nouvel ordre
  eteindre_LEDs();

  // 2. LOGIQUE D'ACTION (MOTEURS + LUMIÈRES)
  if (ordre == 'S') {
    // --- PANNEAU STOP ---
    stop();                               // Le robot s'arrête net
    digitalWrite(LEDR, HIGH);             // LED STeaMi Rouge
    strip.fill(strip.Color(150, 0, 0));   // Bandeau Robot Rouge
  }
  else if (ordre == 'V') {
    // --- PANNEAU 30 KM/H ---
    avant(120);                           // Le robot avance (Vitesse modérée 120 sur 255)
    digitalWrite(LEDG, HIGH);             // LED STeaMi Verte
    strip.fill(strip.Color(0, 150, 0));   // Bandeau Robot Vert
  }
  else if (ordre == 'I') {
    // --- PANNEAU SENS INTERDIT ---
    arriere(120);                         // Le robot recule
    digitalWrite(LEDB, HIGH);             // LED STeaMi Bleue
    strip.fill(strip.Color(0, 0, 150));   // Bandeau Robot Bleu
  }
  else if (ordre == 'N') {
    // --- AUCUN PANNEAU (Mode Normal) ---
    avant(150);                           // Le robot roule à sa vitesse de croisière (150)
    // Les LEDs restent éteintes.
  }

  // 3. On affiche la lumière
  strip.show();
}
//------------------- fin de la fonction gestion IA : -----------------
