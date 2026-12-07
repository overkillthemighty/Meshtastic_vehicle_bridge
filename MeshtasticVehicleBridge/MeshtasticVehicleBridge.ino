// -----------------------------------------------------------------------------
// INCLUDES
// -----------------------------------------------------------------------------
#include <SoftwareSerial.h>
#include <DS3231.h>
#include <TinyGPSPlus.h>
#include <Wire.h> // Ensure Wire library is included for I2C
#include <avr/pgmspace.h> // Required for F() macro and PROGMEM
#include <EEPROM.h>

// -----------------------------------------------------------------------------
// PIN ASSIGNMENTS
// -----------------------------------------------------------------------------
// Hardware Serial (Pins 0 RX, 1 TX) is used for Heltec communication & Debug
const int evoRxPin = 10;   // RX from Fortin Evo
const int evoTxPin = 11;   // TX to Fortin Evo
const int gpsRxPin = 4;    // RX from GPS Module TX
const int gpsTxPin = 5;    // Dummy TX for the GPS port: we never transmit, leave this pin unconnected.
                           // (SoftwareSerial needs a real pin here; -1 makes it write to an invalid register.)
const int statusLedPin = LED_BUILTIN; // Use the built-in LED

// -----------------------------------------------------------------------------
// CONSTANTS & BUFFERS
// -----------------------------------------------------------------------------
const unsigned int MAX_INPUT = 50; // Max length for incoming commands
const int NONCE_LENGTH = 16;       // Length of nonce string
const int MAX_COMMAND_PART_LEN = 10; // Estimated max length of command word (e.g., "SETTIME")
const int MAX_TIMESTAMP_PART_LEN = 15; // Max length of raw timestamp part (e.g., "20240101120000")
const int MAX_NONCE_PART_LEN = NONCE_LENGTH; // Max length of nonce part in SETTIME
const int MAX_ARGS_PART_LEN = 14 + 1 + NONCE_LENGTH; // Everything after the command word: "YYYYMMDDHHMMSS,<nonce>"
const long MAX_TIME_DIFF_MINUTES = 5; // Commands must be within this many minutes of the RTC
const int MAX_STATUS_RESPONSE_LEN = 30; // Max expected length for Evo status response
const int MAX_NOTIFICATION_LEN = MAX_STATUS_RESPONSE_LEN + 20; // Max length for outgoing notifications
const int debugEnabledAddress = 0; // EEPROM address of the debug on/off flag
const int theftWatchAddress = 1;   // EEPROM address of the theft-watch on/off flag

// -----------------------------------------------------------------------------
// FORTIN EVO-ALL DATA-LINK CODES
// -----------------------------------------------------------------------------
// From the reverse-engineered EvoLink project (https://github.com/psychogenic/EvoLink).
// Not verified against a live module yet.
// Commands we send:
const byte EVO_LOCK            = 0x10;
const byte EVO_UNLOCK          = 0x11;
const byte EVO_PARKLIGHT_ON    = 0x1B;
const byte EVO_PARKLIGHT_OFF   = 0x1C;
const byte EVO_PING_REQUEST    = 0x41;
const byte EVO_REQ_INPUT       = 0x45; // Reply: status bitmask
const byte EVO_WAKEUP          = 0x46; // Must precede a command
const byte EVO_REMOTE_START    = 0x47;
const byte EVO_REMOTE_STOP     = 0x48;
// Events the EVO sends:
const byte EVO_EVT_STARTER_ON     = 0x3A;
const byte EVO_EVT_STARTER_OFF    = 0x3B;
const byte EVO_EVT_UNLOCK_DISARM  = 0x3C;
const byte EVO_EVT_DOOR_OPENED    = 0x50;
const byte EVO_EVT_HOOD_OPENED    = 0x52;
const byte EVO_EVT_TRUNK_OPENED   = 0x54;
const byte EVO_EVT_TACH_ON        = 0x5A;
const byte EVO_EVT_VSS_OVER_15MPH = 0x5D;
const byte EVO_EVT_SHOCK          = 0x5E;
const byte EVO_EVT_ALARM_PREWARN  = 0x5F;
const byte EVO_EVT_PING           = 0x60;
const byte EVO_EVT_PONG           = 0x61;
const byte EVO_EVT_TILT           = 0x62;
const byte EVO_EVT_KEY_IN         = 0x67;
// Timing
const unsigned long EVO_WAKE_DELAY_MS       = 100;  // Pause after the wake-up byte (a guess; tune if commands are missed)
const unsigned long EVO_RESPONSE_MIN_MS     = 105;  // A reply arrives no sooner than this after a request
const unsigned long EVO_RESPONSE_TIMEOUT_MS = 1000; // Give up waiting for a reply after this
const unsigned long LIGHTS_FLASH_MS         = 5000; // How long LIGHTS keeps the parking lights on
const unsigned long ALERT_MIN_INTERVAL_MS   = 15000; // At most one theft alert this often

// Timestamp format lengths (remain the same)
const int TIMESTAMP_LENGTH_SHORT = 9;        // YMMDDHHMM
const int TIMESTAMP_LENGTH_LONG_SS = 14;     // YYYYMMDDHHMMSS
const int TIMESTAMP_LENGTH_LONG_YY = 10;     // YYMMDDHHMM
const int TIMESTAMP_LENGTH_SET = 14;         // YYYYMMDDHHMMSS (for SETTIME command)

const int TIMEZONE_OFFSET_SECONDS = -7 * 3600; // Standard offset in seconds for MST
const bool ENABLE_DST = true;                // Set to true to enable Daylight Saving Time compensation

// DST Rules Table (Stored in PROGMEM to save RAM)
// Format: { Start Month, Start Day, End Month, End Day }
const int DST_RULES[][4] PROGMEM = {
  {3, 9, 11, 2},   // 2025
  {3, 8, 11, 1},   // 2026
  {3, 14, 11, 7},  // 2027
  {3, 12, 11, 5},  // 2028
  {3, 11, 11, 4},  // 2029
  {3, 10, 11, 3},  // 2030
  {3, 9, 11, 2},   // 2031
  {3, 14, 11, 7},  // 2032
  {3, 13, 11, 6},  // 2033
  {3, 12, 11, 5}   // 2034
};
const int DST_START_YEAR = 2025;
const int NUM_DST_YEARS = sizeof(DST_RULES) / sizeof(DST_RULES[0]);

// -----------------------------------------------------------------------------
// GLOBAL VARIABLES
// -----------------------------------------------------------------------------
SoftwareSerial evoSerial(evoRxPin, evoTxPin);
SoftwareSerial gpsSerial(gpsRxPin, gpsTxPin); // Initialized but not necessarily listening

DS3231 rtc;
TinyGPSPlus gps;

bool gpsActive = false;
bool debugEnabled = false;
bool theftWatch = false; // When on, door/shock/tilt/motion events are sent as alerts

// Nonce (Use char array instead of String)
char currentNonce[NONCE_LENGTH + 1] = ""; // +1 for null terminator
bool nonceRequested = false;

// Reusable buffers for string manipulation (reduces stack usage in functions)
char commandPartBuffer[MAX_COMMAND_PART_LEN + 1];
char timestampPartBuffer[MAX_ARGS_PART_LEN + 1]; // Holds the timestamp, or "timestamp,nonce" for SETTIME
char notificationBuffer[MAX_NOTIFICATION_LEN + 1];

// -----------------------------------------------------------------------------
// FUNCTION PROTOTYPES
// -----------------------------------------------------------------------------
void processCommand(const char * cmdPart, const char * tsPart); // Modified signature
bool evoSend(byte code);
int evoRequest(byte code);
void pollEvo();
void handleEvoEvent(byte b);
void sendAlert(const __FlashStringHelper * message);
void handleEvoCommand(byte code, const __FlashStringHelper * sentMessage);
void handleFlashLights();
void handleStatusCheck();
void handlePing();
void setTheftWatch(bool on);
void sendNotification(const char * message); // Use const char*
void sendNotificationPGM(const __FlashStringHelper * message); // For F() macro strings
void printDebug(const char * message);
void printDebugPGM(const __FlashStringHelper * message);
void printDebugln(const char * message);
void printDebuglnPGM(const __FlashStringHelper * message);
void syncTimeFromGPS();
void requestNonce();
void handleSetTimeCommand(const char * timestamp, const char * nonce); // Use const char*
void generateNonce(char* buffer, int length); // Writes to buffer
void blinkStatusLed(byte times, int duration);
void processIncomingByte (const byte inByte);
void process_data (const char * data);
long getTimeCode();
bool isDST();
long minutesSince2000(int year, byte month, byte day, byte hour, byte minute);
byte daysInMonth(int year, byte month);
int resolveYearFromLastDigit(int lastDigit);

// -----------------------------------------------------------------------------
// SETUP
// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(9600);
  Serial.println(F("Vehicle Remote System Starting...")); 

  // Read the debugEnabled value from EEPROM
  // A blank ATmega EEPROM reads 0xFF, so only an explicit 1 means "on".
  // Debug output shares the Heltec serial port and would be broadcast on the mesh.
  debugEnabled = (EEPROM.read(debugEnabledAddress) == 1);
  printDebuglnPGM(F("Debug output enabled."));

  theftWatch = (EEPROM.read(theftWatchAddress) == 1);
  if (theftWatch) { Serial.println(F("Theft watch is ON.")); }

  evoSerial.begin(9600);
  printDebuglnPGM(F("Evo Serial Initialized."));

  Wire.begin();
  printDebuglnPGM(F("RTC Initialized."));

  printDebugPGM(F("Current timecode: "));
  long currentTime = getTimeCode(); // Convert long to char array for printing (to avoid String)
  char timeStr[12]; // Enough for YMMDDHHMM + sign + null
  ltoa(currentTime, timeStr, 10); //  Convert long to string base 10
  printDebug(timeStr);

  if (ENABLE_DST && isDST()) { 
    printDebuglnPGM(F(" (DST Active, Offset Applied in check)")); // Clarify output
    // The timestamp comparison logic handles DST adjustment
  } else {
    printDebuglnPGM(F(" (Standard Time)"));
  }

  pinMode(statusLedPin, OUTPUT);
  digitalWrite(statusLedPin, LOW);
  blinkStatusLed(2, 250);
}

// -----------------------------------------------------------------------------
// LOOP
// -----------------------------------------------------------------------------
void loop() {
  while (Serial.available() > 0) {
    processIncomingByte(Serial.read());
  }

  pollEvo(); // Events from the EVO (door opened, remote start running, ...)

  delay(10);
}

// -----------------------------------------------------------------------------
// SERIAL DATA PROCESSING (Hardware Serial - Heltec)
// -----------------------------------------------------------------------------
void processIncomingByte (const byte inByte) {
  static char input_line [MAX_INPUT]; // Persistent buffer for line assembly
  static unsigned int input_pos = 0;

  switch (inByte) {
    case '\n':
      input_line [input_pos] = '\0'; // Null terminate
      if (input_pos > 0) {
          process_data (input_line);
      }
      input_pos = 0; // Reset buffer
      break;
    case '\r':
      break; // Discard CR
    default:
      if (input_pos < (MAX_INPUT - 1)) {
        input_line [input_pos++] = (char)inByte; // Cast to char
      } else {
         printDebuglnPGM(F("Error: Command buffer overflow."));
         input_pos = 0; // Reset buffer
      }
      break;
  }
}

// Modified process_data to handle prefix and trim trailing whitespace
void process_data (const char * data) {
  printDebugPGM(F("Raw data received: "));
  printDebugln(data);

  const char* commandStart = data; // Points to the start of the actual command

  // Find the position of ": "
  const char* separator = strstr(data, ": ");

  if (separator != NULL) {
    int prefixLength = separator - data;
    if (prefixLength >= 1 && prefixLength <= 4) {
        commandStart = separator + 2; // Move pointer past ": "
        printDebugPGM(F("Stripped prefix. Command data: "));
        printDebugln(commandStart);
    } else {
        printDebugPGM(F("Warning: Found ': ' but prefix length "));
        char lenStr[4]; itoa(prefixLength, lenStr, 10); printDebug(lenStr);
        printDebuglnPGM(F(". Processing entire string."));
    }
  } else {
    printDebuglnPGM(F("No ': ' prefix found. Processing entire string."));
  }

  // --- Parse the commandStart string into command and timestamp parts ---
  commandPartBuffer[0] = '\0';
  timestampPartBuffer[0] = '\0';

  // Make a temporary copy to safely use strtok_r or manual parsing
  char tempCmdData[MAX_INPUT];
  safeStringCopy(tempCmdData, commandStart, MAX_INPUT); // Use safe copy

  char *delimiterPos = NULL;
  char *startPtr = tempCmdData;

  // Find the first delimiter (comma or space)
  delimiterPos = strchr(startPtr, ',');
  if (delimiterPos == NULL) {
    delimiterPos = strchr(startPtr, ' ');
  }

  if (delimiterPos != NULL) {
    // Found delimiter
    *delimiterPos = '\0'; // Split the string
    safeStringCopy(commandPartBuffer, startPtr, MAX_COMMAND_PART_LEN + 1); // Safe copy
    safeStringCopy(timestampPartBuffer, delimiterPos + 1, MAX_ARGS_PART_LEN + 1); // Safe copy
  } else {
    // No delimiter, treat the whole thing as the command part
    safeStringCopy(commandPartBuffer, startPtr, MAX_COMMAND_PART_LEN + 1); // Safe copy
    // timestampPartBuffer remains empty ("")
  }

  // --- Clean the command part ---
  cleanString(commandPartBuffer);

  // --- Trim leading and trailing whitespace from commandPartBuffer ---
  char *start = commandPartBuffer;
  char *end = commandPartBuffer + strlen(commandPartBuffer) - 1;

  // Trim leading space
  while (*start == ' ' && start <= end) {
    start++;
  }

  // Trim trailing space
  while (*end == ' ' && end >= start) {
    *end = '\0';
    end--;
  }

  if (start > end) {
    commandPartBuffer[0] = '\0';
    start = commandPartBuffer;
  }

  printDebugPGM(F("Trimmed Command Part: '"));
  printDebug(commandPartBuffer);
  printDebuglnPGM(F("'"));
  printDebugPGM(F("Timestamp Part: '"));
  printDebug(timestampPartBuffer);
  printDebuglnPGM(F("'"));

  // Pass the pointer to the trimmed command within the buffer
  processCommand(commandPartBuffer, timestampPartBuffer);
}

// -----------------------------------------------------------------------------
// DEBUG OUTPUT FUNCTIONS
// -----------------------------------------------------------------------------
void printDebug(const char * message) {
  if (debugEnabled) { Serial.print(message); }
}
void printDebugPGM(const __FlashStringHelper * message) {
  if (debugEnabled) { Serial.print(message); }
}
void printDebugln(const char * message) {
  if (debugEnabled) { Serial.println(message); }
}
void printDebuglnPGM(const __FlashStringHelper * message) {
  if (debugEnabled) { Serial.println(message); }
}


// -----------------------------------------------------------------------------
// NOTIFICATION FUNCTION 
// -----------------------------------------------------------------------------
// Send RAM-based string
void sendNotification(const char * message) {
  Serial.println(message);
  // Optionally, also print to debug output if enabled
  if (debugEnabled) {
      // Avoid printing nonce twice if debug on
      if (strstr(message, "NONCE,") == NULL) {
        printDebugPGM(F("Sent Notification: "));
        printDebugln(message);
      }
  }
}
// Send Flash-based string (using F() macro)
void sendNotificationPGM(const __FlashStringHelper * message) {
    Serial.println(message);
    if (debugEnabled) {
      printDebugPGM(F("Sent Notification: "));
      printDebuglnPGM(message);
    }
}

// -----------------------------------------------------------------------------
// COMMAND PROCESSING (Using C strings - CORRECTED ORDER + Extra Debug)
// -----------------------------------------------------------------------------
void processCommand(const char * cmdPart, const char * tsPart) {
    printDebugPGM(F("Processing Command='")); printDebug(cmdPart);
    printDebugPGM(F("', Timestamp='")); printDebug(tsPart); printDebuglnPGM(F("'"));

    // --- Handle commands that DO NOT require a timestamp first ---
    if (strcmp(cmdPart, "DEBUG") == 0) {
        debugEnabled = !debugEnabled;
        EEPROM.write(debugEnabledAddress, debugEnabled); // Update EEPROM
        strcpy(notificationBuffer, "Debug output ");
        strcat(notificationBuffer, debugEnabled ? "ENABLED" : "DISABLED");
        sendNotification(notificationBuffer);
        return; // Handled DEBUG
    }

    // --- VERY IMPORTANT: Protect cmdPart before strcmp ---
    char tempCmdPart[MAX_COMMAND_PART_LEN + 1]; // Temporary buffer
    safeStringCopy(tempCmdPart, cmdPart, MAX_COMMAND_PART_LEN + 1); // Safe copy
    cleanString(tempCmdPart); // Clean the copy
    trimWhitespace(tempCmdPart); // Trim the copy

    printDebugPGM(F("cmdPart: '"));

    char lenStr[4]; itoa(strlen(tempCmdPart), lenStr, 10); // Use tempCmdPart
    printDebugPGM(F("Checking SYNC: cmdPart='")); printDebug(tempCmdPart); // Use tempCmdPart
    printDebugPGM(F("', length=")); printDebug(lenStr); printDebugPGM(F("... "));

    if (strcmp(tempCmdPart, "SYNC") == 0) { // Use tempCmdPart
        printDebuglnPGM(F("SYNC command recognized."));
        syncTimeFromGPS();
        return; // Handled SYNC
    }
    // If strcmp didn't match, print failure
    printDebuglnPGM(F("strcmp for SYNC failed."));


    if (strcmp(cmdPart, "MANSYNC") == 0) {
        // Timestamp (tsPart) is ignored for MANSYNC
        printDebuglnPGM(F("MANSYNC command recognized."));
        requestNonce();
        return; // Handled MANSYNC
    }

    if (strcmp(cmdPart, "PING") == 0) {
        // Harmless link test, so no timestamp needed (handy before the clock is set)
        handlePing();
        return;
    }

    // --- Handle SETTIME which has a specific timestamp/nonce format ---
    // (Rest of the function is identical to the previous version...)
    if (strcmp(cmdPart, "SETTIME") == 0) {
        printDebuglnPGM(F("SETTIME command recognized."));
        if (tsPart == NULL || tsPart[0] == '\0') {
             printDebuglnPGM(F("Error: SETTIME requires timestamp and nonce."));
             sendNotificationPGM(F("Error: SETTIME format invalid."));
             return;
        }
        char timestamp[TIMESTAMP_LENGTH_SET + 1] = "";
        char nonce[MAX_NONCE_PART_LEN + 1] = "";
        const char *commaPos = strchr(tsPart, ',');
        if (commaPos != NULL) {
            int tsLen = commaPos - tsPart;
            if (tsLen == TIMESTAMP_LENGTH_SET) {
                strncpy(timestamp, tsPart, tsLen); timestamp[tsLen] = '\0';
                strncpy(nonce, commaPos + 1, MAX_NONCE_PART_LEN); nonce[MAX_NONCE_PART_LEN] = '\0';
                handleSetTimeCommand(timestamp, nonce);
            } else {
                printDebuglnPGM(F("Error: Invalid timestamp length in SETTIME."));
                sendNotificationPGM(F("Error: Invalid SETTIME timestamp format."));
            }
        } else {
            printDebuglnPGM(F("Error: Nonce missing in SETTIME command (comma not found)."));
            sendNotificationPGM(F("Error: Nonce missing in SETTIME."));
        }
        return;
    }

    // --- Timestamp Validation Required For All Remaining Commands ---
    if (tsPart == NULL || tsPart[0] == '\0') {
        printDebuglnPGM(F("Error: Command requires a timestamp, but none provided."));
        sendNotificationPGM(F("Error: Timestamp required."));
        return;
    }

    // --- Timestamp parsing and validation ---
    printDebuglnPGM(F("Timestamp provided. Proceeding with validation..."));
    char extractedTimestamp[MAX_TIMESTAMP_PART_LEN + 1] = "";
    int tsPos = 0;
    const char *p = tsPart;
    while (*p && tsPos < MAX_TIMESTAMP_PART_LEN) {
        if (isdigit(*p)) { extractedTimestamp[tsPos++] = *p; } p++;
    }
    extractedTimestamp[tsPos] = '\0';
    int actualTimestampLength = strlen(extractedTimestamp);
    printDebugPGM(F("Extracted Timestamp Digits: ")); printDebug(extractedTimestamp);
    printDebugPGM(F(" (Length: ")); itoa(actualTimestampLength, lenStr, 10); printDebug(lenStr);
    printDebuglnPGM(F(")"));
    // --- Check if timestamp is a valid length ---
    if (actualTimestampLength != TIMESTAMP_LENGTH_SHORT && actualTimestampLength != TIMESTAMP_LENGTH_LONG_SS && actualTimestampLength != TIMESTAMP_LENGTH_LONG_YY) {
        printDebuglnPGM(F("Error: Invalid timestamp format length after extraction."));
        sendNotificationPGM(F("Error: Invalid timestamp format length.")); return;
    }
    int year = 0, month = 0, day = 0, hour = 0, minute = 0;
    int y_tmp, M_tmp, d_tmp, h_tmp, m_tmp; bool parseSuccess = false;
    // --- Split timestamp into components depending on total length ---
    if (actualTimestampLength == TIMESTAMP_LENGTH_SHORT) {          // YMMDDHHMM
        if (sscanf(extractedTimestamp, "%1d%2d%2d%2d%2d", &y_tmp, &M_tmp, &d_tmp, &h_tmp, &m_tmp) == 5) {
            year = resolveYearFromLastDigit(y_tmp); parseSuccess = true; }
    } else if (actualTimestampLength == TIMESTAMP_LENGTH_LONG_SS) { // YYYYMMDDHHMMSS
        if (sscanf(extractedTimestamp, "%4d%2d%2d%2d%2d%*2d", &y_tmp, &M_tmp, &d_tmp, &h_tmp, &m_tmp) == 5) {
            year = y_tmp; parseSuccess = true; }
    } else if (actualTimestampLength == TIMESTAMP_LENGTH_LONG_YY) { // YYMMDDHHMM
        if (sscanf(extractedTimestamp, "%2d%2d%2d%2d%2d", &y_tmp, &M_tmp, &d_tmp, &h_tmp, &m_tmp) == 5) {
            year = 2000 + y_tmp; parseSuccess = true; }
    }
    if (parseSuccess) { month = M_tmp; day = d_tmp; hour = h_tmp; minute = m_tmp; }
    if (!parseSuccess) {
        printDebuglnPGM(F("Error: Failed to parse timestamp components."));
        sendNotificationPGM(F("Error: Timestamp parsing failed.")); return;
    }
    // --- Validate timestamp components ---
    if (year < 2000 || year > 2099 || month < 1 || month > 12 || day < 1 || day > daysInMonth(year, month) ||
        hour < 0 || hour > 23 || minute < 0 || minute > 59) {
        printDebuglnPGM(F("Error: Invalid timestamp values (out of range)."));
        sendNotificationPGM(F("Error: Invalid timestamp values.")); return;
    }
    // Compare as real minutes so hour/day/month boundaries don't break the check
    long currentTime = getTimeCode();
    long receivedTime = minutesSince2000(year, month, day, hour, minute);
    char numStr[12]; // Big enough for any long, sign and terminator
    printDebugPGM(F("Current time (min since 2000, local): ")); ltoa(currentTime, numStr, 10); printDebugln(numStr);
    printDebugPGM(F("Received time (min since 2000):       ")); ltoa(receivedTime, numStr, 10); printDebugln(numStr);
    long timeDiff = currentTime - receivedTime;
    if (timeDiff < 0) timeDiff = -timeDiff;
    if (timeDiff > MAX_TIME_DIFF_MINUTES) {
        printDebuglnPGM(F("Error: Timestamp too old or in the future."));
        sendNotificationPGM(F("Error: Timestamp invalid (time diff).")); return;
    }

    // --- Timestamp is Valid - Process the specific command ---
    printDebugPGM(F("Timestamp valid. Processing command: ")); printDebugln(cmdPart);
    if      (strcmp(cmdPart, "START") == 0)     { handleEvoCommand(EVO_REMOTE_START,  F("Remote start sent.")); }
    else if (strcmp(cmdPart, "STOP") == 0)      { handleEvoCommand(EVO_REMOTE_STOP,   F("Remote stop sent.")); }
    else if (strcmp(cmdPart, "LOCK") == 0)      { handleEvoCommand(EVO_LOCK,          F("Lock sent.")); }
    else if (strcmp(cmdPart, "UNLOCK") == 0)    { handleEvoCommand(EVO_UNLOCK,        F("Unlock sent.")); }
    else if (strcmp(cmdPart, "LIGHTSON") == 0)  { handleEvoCommand(EVO_PARKLIGHT_ON,  F("Parking lights on.")); }
    else if (strcmp(cmdPart, "LIGHTSOFF") == 0) { handleEvoCommand(EVO_PARKLIGHT_OFF, F("Parking lights off.")); }
    else if (strcmp(cmdPart, "LIGHTS") == 0)    { handleFlashLights(); }
    else if (strcmp(cmdPart, "STATUS") == 0)    { handleStatusCheck(); }
    else if (strcmp(cmdPart, "THEFTON") == 0)   { setTheftWatch(true); }
    else if (strcmp(cmdPart, "THEFTOFF") == 0)  { setTheftWatch(false); }
    else {
        printDebuglnPGM(F("Unknown command after timestamp validation."));
        sendNotificationPGM(F("Unknown command received."));
    }
} // End of processCommand

// -----------------------------------------------------------------------------
// RTC TIME HANDLING
// -----------------------------------------------------------------------------
long getTimeCode() {
  // --- Get current timecode ---
  bool century = false; bool h12Flag; bool pmFlag;
  byte currentYearRtc = rtc.getYear(); 
  byte currentMonthRtc = rtc.getMonth(century); 
  byte currentDayRtc = rtc.getDate();
  byte currentHourRtc = rtc.getHour(h12Flag, pmFlag); 
  byte currentMinuteRtc = rtc.getMinute();
  if (h12Flag) { 
    if (pmFlag && currentHourRtc != 12) currentHourRtc += 12; 
    if (!pmFlag && currentHourRtc == 12) currentHourRtc = 0; 
  }
  // The RTC holds local standard time; add an hour during DST.
  // Working in minutes means the extra hour rolls over days and months correctly.
  long minutes = minutesSince2000(2000 + currentYearRtc, currentMonthRtc, currentDayRtc, currentHourRtc, currentMinuteRtc);
  if (ENABLE_DST && isDST()) {
    minutes += 60;
  }
  return minutes;
}

// syncTimeFromGPS - Called to sync the RTC to the GPS module.
void syncTimeFromGPS() {
  printDebuglnPGM(F("Initiating GPS time synchronization..."));
  blinkStatusLed(5, 100);

  printDebuglnPGM(F("Stopping Evo Serial..."));
  if (evoSerial.isListening()) { evoSerial.end(); }
  gpsActive = true;
  delay(500);

  printDebuglnPGM(F("Starting GPS Serial..."));
  gpsSerial.begin(9600);
  delay(1000);
  gpsSerial.listen();

  unsigned long startTime = millis();
  bool timeSet = false;
  const unsigned long gpsTimeout = 10000;

  printDebugPGM(F("Trying to get GPS fix for up to "));
  char timeOutStr[6]; ltoa(gpsTimeout / 1000, timeOutStr, 10); printDebug(timeOutStr);
  printDebuglnPGM(F(" seconds..."));


  while (millis() - startTime < gpsTimeout && !timeSet) {
      while (gpsSerial.available() > 0) {
          gps.encode(gpsSerial.read());
      }

      if (gps.time.isValid() && gps.date.isValid() && gps.time.isUpdated() && gps.date.isUpdated()) {
          // Print GPS time using char buffers/itoa if debug enabled
          if(debugEnabled) {
            char buf[30]; // Buffer for date/time string
            snprintf_P(buf, sizeof(buf), PSTR("GPS Fix: %d-%02d-%02d %02d:%02d:%02d"),
                gps.date.year(), gps.date.month(), gps.date.day(),
                gps.time.hour(), gps.time.minute(), gps.time.second());
            printDebugln(buf);
          }

          // Convert UTC to local standard time (DST is applied later, in getTimeCode)
          int gpsHour = gps.time.hour(); int gpsDay = gps.date.day();
          int gpsMonth = gps.date.month(); int gpsYear = gps.date.year();
          int adjustedHour = gpsHour + (TIMEZONE_OFFSET_SECONDS / 3600);
          // Roll the date back or forward, including month and year boundaries
          if (adjustedHour < 0) {
            adjustedHour += 24;
            gpsDay--;
            if (gpsDay < 1) {
              gpsMonth--;
              if (gpsMonth < 1) { gpsMonth = 12; gpsYear--; }
              gpsDay = daysInMonth(gpsYear, gpsMonth);
            }
          } else if (adjustedHour >= 24) {
            adjustedHour -= 24;
            gpsDay++;
            if (gpsDay > daysInMonth(gpsYear, gpsMonth)) {
              gpsDay = 1;
              gpsMonth++;
              if (gpsMonth > 12) { gpsMonth = 1; gpsYear++; }
            }
          }


          // Set RTC (same as before)
          rtc.setYear(gpsYear % 100); rtc.setMonth(gpsMonth); rtc.setDate(gpsDay);
          rtc.setHour(adjustedHour); rtc.setMinute(gps.time.minute()); rtc.setSecond(gps.time.second());

          printDebuglnPGM(F("RTC updated from GPS (Timezone Adjusted)."));
          sendNotificationPGM(F("RTC synchronized with GPS time."));
          timeSet = true;
      }
      delay(5); // Yield
  } // End GPS fix wait loop

  printDebuglnPGM(F("Stopping GPS Serial..."));
  if(gpsSerial.isListening()) { gpsSerial.end(); }
  gpsActive = false;

  printDebuglnPGM(F("Restarting Evo Serial..."));
  evoSerial.begin(9600);
  evoSerial.listen();
  printDebuglnPGM(F("Evo Serial restarted."));

  if (!timeSet) {
    printDebuglnPGM(F("Error: Could not get valid time from GPS within timeout."));
    sendNotificationPGM(F("Error: GPS time sync failed (timeout)."));
  }
  blinkStatusLed(3, 250);
}

// requestNonce (Using char array)
void requestNonce() {
  randomSeed(analogRead(A0)); // Seed from an unused analog pin
  generateNonce(currentNonce, NONCE_LENGTH); // Generate into the global buffer
  printDebugPGM(F("Generated Nonce: ")); printDebugln(currentNonce);

  // Construct message using notificationBuffer
  strcpy(notificationBuffer, "NONCE,");
  strncat(notificationBuffer, currentNonce, MAX_NOTIFICATION_LEN - strlen(notificationBuffer) - 1);
  sendNotification(notificationBuffer);

  nonceRequested = true;
}

// handleSetTimeCommand (Using C strings)
void handleSetTimeCommand(const char * timestamp, const char * nonce) {
    printDebugPGM(F("HandleSetTime: TS=")); printDebug(timestamp);
    printDebugPGM(F(", Nonce=")); printDebugln(nonce);
    printDebugPGM(F("Expected Nonce: ")); printDebugln(currentNonce);
    printDebugPGM(F("Nonce Requested Flag: ")); printDebugln(nonceRequested ? "true" : "false");

    // Note: strcmp returns 0 if strings are equal
    if (nonceRequested && currentNonce[0] != '\0' && strcmp(nonce, currentNonce) == 0) {
        printDebuglnPGM(F("Nonce verified. Setting RTC time manually."));

        if (strlen(timestamp) == TIMESTAMP_LENGTH_SET) { // YYYYMMDDHHMMSS
            int year, month, day, hour, minute, second;
            if (sscanf(timestamp, "%4d%2d%2d%2d%2d%2d", &year, &month, &day, &hour, &minute, &second) == 6) {
                if (year >= 2000 && year <= 2099 && month >= 1 && month <= 12 && day >= 1 && day <= 31 && hour >= 0 && hour <= 23 && minute >= 0 && minute <= 59 && second >= 0 && second <= 59) {
                    rtc.setYear(year - 2000); rtc.setMonth(month); rtc.setDate(day);
                    rtc.setHour(hour); rtc.setMinute(minute); rtc.setSecond(second);
                    printDebuglnPGM(F("RTC time set manually."));
                    sendNotificationPGM(F("RTC time set manually."));
                    blinkStatusLed(4, 200);
                } else {
                    printDebuglnPGM(F("Error: Parsed SETTIME timestamp values out of range."));
                    sendNotificationPGM(F("Error: Invalid SETTIME timestamp values."));
                }
            } else {
                printDebuglnPGM(F("Error: Failed to parse SETTIME timestamp using sscanf."));
                sendNotificationPGM(F("Error: SETTIME timestamp parsing failed."));
            }
        } else {
            printDebuglnPGM(F("Error: Invalid timestamp length for SETTIME."));
            sendNotificationPGM(F("Error: Invalid SETTIME timestamp format."));
        }
        nonceRequested = false; // Reset state
        currentNonce[0] = '\0'; // Clear nonce
    } else {
        printDebuglnPGM(F("Error: Invalid or expired nonce."));
        sendNotificationPGM(F("Error: Invalid or expired nonce."));
        nonceRequested = false; // Reset state
        currentNonce[0] = '\0'; // Clear nonce
    }
}

// generateNonce (Writes to buffer)
void generateNonce(char* buffer, int length) {
  const char characters[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789";
  const int charLength = sizeof(characters) - 1;
  for (int i = 0; i < length; i++) {
    buffer[i] = characters[random(charLength)];
  }
  buffer[length] = '\0'; // Null terminate
}

// -----------------------------------------------------------------------------
// DST CHECK FUNCTION (Using PROGMEM for table)
// -----------------------------------------------------------------------------
bool isDST() {
  if (!ENABLE_DST) { return false; }

  bool century = false;
  int year = 2000 + rtc.getYear();
  byte month = rtc.getMonth(century);
  byte day = rtc.getDate();

  int yearIndex = year - DST_START_YEAR;

  if (yearIndex < 0 || yearIndex >= NUM_DST_YEARS) {
    // Print year using itoa if debugging needed
    // printDebugPGM(F("Year ")); itoa(year, tempBuf, 10); printDebug(tempBuf); printDebuglnPGM(F(" not in DST lookup table."));
    return false;
  }

  // Read rules from PROGMEM
  byte startMonth = pgm_read_byte(&DST_RULES[yearIndex][0]);
  byte startDay   = pgm_read_byte(&DST_RULES[yearIndex][1]);
  byte endMonth   = pgm_read_byte(&DST_RULES[yearIndex][2]);
  byte endDay     = pgm_read_byte(&DST_RULES[yearIndex][3]);

  // Comparison logic remains the same
  if (month > startMonth && month < endMonth) { return true; }
  if (month == startMonth && day >= startDay) { return true; }
  // Correction: DST typically ends *before* the end day (e.g., transitions early morning)
  // This logic assumes endDay is the *last full day* of DST. Adjust if needed based on exact rule.
  if (month == endMonth && day <= endDay) { return true; }

  return false;
}


// -----------------------------------------------------------------------------
// FORTIN EVO DATA-LINK
// -----------------------------------------------------------------------------
// The EVO-All talks in single bytes at 9600 baud: no framing, no checksum.
// Wake it with EVO_WAKEUP, then send one command byte. Requests that return
// data (status, ping) get a single byte back after at least ~105 ms.
// The EVO also sends single-byte events on its own (door opened, shock, ...).

// Send a wake-up byte followed by one command byte. Returns false if the EVO port is busy.
bool evoSend(byte code) {
  if (gpsActive) { printDebuglnPGM(F("Skipping EVO command: GPS active")); return false; }
  pollEvo(); // Handle anything the EVO already sent so it isn't mistaken for a reply
  evoSerial.write(EVO_WAKEUP);
  delay(EVO_WAKE_DELAY_MS);
  pollEvo();
  evoSerial.write(code);
  if (debugEnabled) {
    printDebugPGM(F("EVO <- 0x")); Serial.println(code, HEX);
  }
  return true;
}

// Send a request and wait for its one-byte reply. Returns the byte, or -1 on timeout.
// Bytes that arrive before the reply window opens are treated as ordinary events.
int evoRequest(byte code) {
  if (!evoSend(code)) return -1;
  unsigned long start = millis();
  while (millis() - start < EVO_RESPONSE_TIMEOUT_MS) {
    if (evoSerial.available() > 0) {
      byte b = evoSerial.read();
      if (millis() - start < EVO_RESPONSE_MIN_MS) {
        handleEvoEvent(b);
      } else {
        if (debugEnabled) { printDebugPGM(F("EVO reply 0x")); Serial.println(b, HEX); }
        return b;
      }
    }
  }
  printDebuglnPGM(F("EVO: no reply."));
  return -1;
}

// Process any bytes the EVO has sent
void pollEvo() {
  while (evoSerial.available() > 0) {
    handleEvoEvent(evoSerial.read());
  }
}

// Send an alert over the mesh, at most one per ALERT_MIN_INTERVAL_MS so a
// rattling door or shock sensor can't flood the channel.
void sendAlert(const __FlashStringHelper * message) {
  static unsigned long lastAlertMs = 0;
  static bool alertSent = false;
  if (alertSent && millis() - lastAlertMs < ALERT_MIN_INTERVAL_MS) {
    printDebugPGM(F("Alert suppressed (rate limit): ")); printDebuglnPGM(message);
    return;
  }
  lastAlertMs = millis();
  alertSent = true;
  Serial.print(F("ALERT: "));
  Serial.println(message);
}

// Act on an unsolicited byte from the EVO
void handleEvoEvent(byte b) {
  if (debugEnabled) { printDebugPGM(F("EVO -> 0x")); Serial.println(b, HEX); }

  // Always reported: confirms whether a remote start actually happened
  switch (b) {
    case EVO_EVT_STARTER_ON:  sendNotificationPGM(F("Engine running (remote start).")); return;
    case EVO_EVT_STARTER_OFF: sendNotificationPGM(F("Remote start ended."));            return;
  }

  // Reported only while theft watch is on
  if (!theftWatch) return;
  switch (b) {
    case EVO_EVT_DOOR_OPENED:     sendAlert(F("Door opened"));              break;
    case EVO_EVT_HOOD_OPENED:     sendAlert(F("Hood opened"));              break;
    case EVO_EVT_TRUNK_OPENED:    sendAlert(F("Trunk opened"));             break;
    case EVO_EVT_UNLOCK_DISARM:   sendAlert(F("Vehicle unlocked/disarmed")); break;
    case EVO_EVT_KEY_IN:          sendAlert(F("Key in ignition"));          break;
    case EVO_EVT_TACH_ON:         sendAlert(F("Engine started"));           break;
    case EVO_EVT_VSS_OVER_15MPH:  sendAlert(F("Vehicle moving over 15 mph")); break;
    case EVO_EVT_SHOCK:           sendAlert(F("Shock sensor triggered"));   break;
    case EVO_EVT_ALARM_PREWARN:   sendAlert(F("Alarm pre-warning"));        break;
    case EVO_EVT_TILT:            sendAlert(F("Tilt sensor triggered"));    break;
    default: break; // Other events are only shown in debug output
  }
}

// -----------------------------------------------------------------------------
// EVO COMMAND HANDLERS
// -----------------------------------------------------------------------------
void handleEvoCommand(byte code, const __FlashStringHelper * sentMessage) {
  if (evoSend(code)) {
    sendNotificationPGM(sentMessage);
    blinkStatusLed(2, 150);
  } else {
    sendNotificationPGM(F("Error: EVO busy, command not sent."));
  }
}

// Turn the parking lights on for a few seconds to help find the vehicle
void handleFlashLights() {
  if (!evoSend(EVO_PARKLIGHT_ON)) { sendNotificationPGM(F("Error: EVO busy, command not sent.")); return; }
  sendNotificationPGM(F("Flashing parking lights."));
  unsigned long start = millis();
  while (millis() - start < LIGHTS_FLASH_MS) { pollEvo(); delay(10); }
  evoSend(EVO_PARKLIGHT_OFF);
}

// Ask the EVO for its input status and report it.
// Reply bits: 0 door, 1 hood, 2 trunk, 3 tach (engine running), 4 handbrake, 5 brake.
void handleStatusCheck() {
  int s = evoRequest(EVO_REQ_INPUT);
  if (s < 0) {
    sendNotificationPGM(F("Status: no response from EVO."));
    return;
  }
  Serial.print(F("STATUS door:"));    Serial.print((s & 0x01) ? F("open") : F("closed"));
  Serial.print(F(" hood:"));          Serial.print((s & 0x02) ? F("open") : F("closed"));
  Serial.print(F(" trunk:"));         Serial.print((s & 0x04) ? F("open") : F("closed"));
  Serial.print(F(" engine:"));        Serial.print((s & 0x08) ? F("on") : F("off"));
  Serial.print(F(" handbrake:"));     Serial.print((s & 0x10) ? F("on") : F("off"));
  Serial.print(F(" brake:"));         Serial.print((s & 0x20) ? F("on") : F("off"));
  Serial.print(F(" watch:"));         Serial.println(theftWatch ? F("on") : F("off"));
}

// Check that the EVO is connected and answering
void handlePing() {
  if (!evoSend(EVO_PING_REQUEST)) { sendNotificationPGM(F("Error: EVO busy, command not sent.")); return; }
  unsigned long start = millis();
  while (millis() - start < EVO_RESPONSE_TIMEOUT_MS) {
    if (evoSerial.available() > 0) {
      byte b = evoSerial.read();
      if (b == EVO_EVT_PING || b == EVO_EVT_PONG) {
        sendNotificationPGM(F("EVO link OK."));
        return;
      }
      handleEvoEvent(b);
    }
  }
  sendNotificationPGM(F("EVO: no reply to ping."));
}

void setTheftWatch(bool on) {
  theftWatch = on;
  EEPROM.update(theftWatchAddress, on ? 1 : 0);
  sendNotificationPGM(on ? F("Theft watch ON.") : F("Theft watch OFF."));
}

// -----------------------------------------------------------------------------
// UTILITY FUNCTIONS
// -----------------------------------------------------------------------------
// Number of days in a month (2000-2099: every 4th year is a leap year)
byte daysInMonth(int year, byte month) {
  static const byte DAYS[12] PROGMEM = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (month < 1 || month > 12) return 31;
  if (month == 2 && (year % 4) == 0) return 29;
  return pgm_read_byte(&DAYS[month - 1]);
}

// Minutes since 2000-01-01 00:00 (valid for 2000-2099).
// Comparing these handles hour, day, month and year boundaries correctly.
long minutesSince2000(int year, byte month, byte day, byte hour, byte minute) {
  long days = (long)(year - 2000) * 365 + (year - 2000 + 3) / 4; // +1 per leap year before this one
  for (byte m = 1; m < month; m++) {
    days += daysInMonth(year, m);
  }
  days += day - 1;
  return (days * 24 + hour) * 60 + minute;
}

// Turn a 1-digit year (from the YMMDDHHMM format) into the full year closest to the RTC's year
int resolveYearFromLastDigit(int lastDigit) {
  int rtcYear = 2000 + rtc.getYear();
  int year = rtcYear - (rtcYear % 10) + lastDigit;
  if (year > rtcYear + 5) year -= 10;
  else if (year < rtcYear - 5) year += 10;
  return year;
}

void safeStringCopy(char *dest, const char *source, int destSize) {
  int i;
  for (i = 0; i < destSize - 1 && source[i] != '\0'; i++) {
    dest[i] = source[i];
  }
  dest[i] = '\0'; // Ensure null termination
}

void trimWhitespace(char *str) {
    char *start = str;
    char *end = str + strlen(str) - 1;

    // Trim leading space
    while (*start == ' ' && start <= end) {
        start++;
    }

    // Trim trailing space
    while (*end == ' ' && end >= start) {
        *end = '\0';
        end--;
    }

    if (start > end) {
        str[0] = '\0';
    } else {
        memmove(str, start, strlen(start) + 1); // Move the trimmed string to the beginning
    }
}

void cleanString(char *str) {
  int i, j = 0;
  for (i = 0; str[i] != '\0'; i++) {
    if (isalnum(str[i])) { // Keep only alphanumeric characters
      str[j++] = str[i];
    }
  }
  str[j] = '\0'; // Null terminate the cleaned string
}

// blinkStatusLed remains the same
void blinkStatusLed(byte times, int duration) {
  for (byte i = 0; i < times; i++) {
    digitalWrite(statusLedPin, HIGH); delay(duration);
    digitalWrite(statusLedPin, LOW);
    if (i < times - 1) { delay(duration); }
  }
}