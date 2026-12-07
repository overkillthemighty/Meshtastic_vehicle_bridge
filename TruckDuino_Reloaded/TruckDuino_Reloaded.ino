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
const int debugEnabledAddress = 0; // Choose an appropriate address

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
void handleRemoteStart();
void handleLock();
void handleUnlock();
void handleParkingLights();
void handleStatusCheck();
void handleTheftDetection();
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
  printDebugPGM(F("Debug Enabled State: "));
  Serial.println(debugEnabled); //prints either 1 or 0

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

  while (evoSerial.available() > 0) {
      char incomingEvo = evoSerial.read();
      if(debugEnabled) {
          Serial.print(incomingEvo); // Echo byte by byte
      }
  }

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
    if (strcmp(cmdPart, "START") == 0) { handleRemoteStart(); }
    else if (strcmp(cmdPart, "LOCK") == 0) { handleLock(); }
    else if (strcmp(cmdPart, "UNLOCK") == 0) { handleUnlock(); }
    else if (strcmp(cmdPart, "LIGHTS") == 0) { handleParkingLights(); }
    else if (strcmp(cmdPart, "STATUS") == 0) { handleStatusCheck(); }
    else if (strcmp(cmdPart, "THEFT") == 0) { handleTheftDetection(); }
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
// EVO COMMAND HANDLERS (Using F() macro)
// -----------------------------------------------------------------------------
void handleRemoteStart() {
  if (gpsActive) { printDebuglnPGM(F("Skipping Evo command: GPS Active")); return; }
  printDebuglnPGM(F("Sending Remote Start command to Evo..."));
  evoSerial.println(F("START")); // Use F() macro
  sendNotificationPGM(F("Remote Start command sent."));
  blinkStatusLed(3, 150);
}

void handleLock() {
    if (gpsActive) { printDebuglnPGM(F("Skipping Evo command: GPS Active")); return; }
  printDebuglnPGM(F("Sending Lock command to Evo..."));
  evoSerial.println(F("LOCK")); // Use F() macro
  sendNotificationPGM(F("Lock command sent."));
  blinkStatusLed(1, 500);
}

void handleUnlock() {
    if (gpsActive) { printDebuglnPGM(F("Skipping Evo command: GPS Active")); return; }
  printDebuglnPGM(F("Sending Unlock command to Evo..."));
  evoSerial.println(F("UNLOCK")); // Use F() macro
  sendNotificationPGM(F("Unlock command sent."));
  blinkStatusLed(1, 250);
}

void handleParkingLights() {
    if (gpsActive) { printDebuglnPGM(F("Skipping Evo command: GPS Active")); return; }
  printDebuglnPGM(F("Sending Parking Lights command to Evo..."));
  evoSerial.println(F("LIGHTS")); // Use F() macro
  sendNotificationPGM(F("Parking Lights command sent."));
  blinkStatusLed(2, 100);
}

// handleStatusCheck (Using char array for response)
void handleStatusCheck() {
    if (gpsActive) { printDebuglnPGM(F("Skipping Evo command: GPS Active")); return; }
    printDebuglnPGM(F("Requesting status from Evo..."));
    evoSerial.println(F("STATUS?")); // Use F() macro

    char statusResponse[MAX_STATUS_RESPONSE_LEN + 1];
    int responsePos = 0;
    statusResponse[0] = '\0'; // Clear buffer initially

    unsigned long statusStartTime = millis();
    const unsigned long statusTimeout = 2000;

    while (millis() - statusStartTime < statusTimeout) {
        if (evoSerial.available() > 0) {
            char c = evoSerial.read();
            if (c == '\n' || c == '\r') { // Treat newline or CR as terminator
                if (responsePos > 0) break; // Exit loop if we have content and see terminator
                else continue; // Ignore leading terminators
            }
            // Add character if buffer has space (leave room for null)
            if (responsePos < MAX_STATUS_RESPONSE_LEN) {
                statusResponse[responsePos++] = c;
                statusResponse[responsePos] = '\0'; // Keep it null-terminated
            } else {
                // Buffer full, stop reading this response line
                printDebuglnPGM(F("Warning: Evo status response exceeded buffer."));
                break;
            }
        }
    }
    // statusResponse now holds the trimmed response (up to MAX_STATUS_RESPONSE_LEN)

    printDebugPGM(F("Evo Status Response: ")); printDebugln(statusResponse);

    if (responsePos > 0) {
       // Construct notification using buffer
       strcpy(notificationBuffer, "Vehicle status: ");
       strncat(notificationBuffer, statusResponse, MAX_NOTIFICATION_LEN - strlen(notificationBuffer) - 1);
       sendNotification(notificationBuffer);
    } else {
       printDebuglnPGM(F("No status response received from Evo."));
       sendNotificationPGM(F("Vehicle status check: No response."));
    }
}


void handleTheftDetection() {
  printDebuglnPGM(F("Theft detection logic to be implemented."));
  sendNotificationPGM(F("Theft detection running (placeholder)."));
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