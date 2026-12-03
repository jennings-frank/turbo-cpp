#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <SPI.h>
#include <LittleFS.h>
#include <Shrike.h>
#include "esp_netif.h"
#include "lwip/lwip_napt.h"
#include "dhcpserver/dhcpserver.h"
#include "dhcpserver/dhcpserver_options.h"
#include "bitstream.h"

// HOST AP CREDENTIALS - CHANGE THIS
// Upstream Wi-Fi Access Point (Internet Source)
const char* STA_SSID = "XXXXXXXXX";
const char* STA_PASS = "XXXXXXXXX";

// Wi-Fi Access Point Credentials (TURBO-CPP hotspot) - CHANGE THIS
const char* AP_SSID = "TURBO-CPP";
const char* AP_PASS = "12345678";

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
ShrikeFlash fpga;

// --- Hardware & Interpreter State ---
uint8_t fpgaRegs[16] = {0};
volatile bool breakFlag = false;
volatile bool runRequested = false;
volatile bool isRunning = false;

volatile bool waitingForScanf = false;
long scanfValue = 0;

// Non-blocking keyboard buffer for kbhit() / getch()
volatile int lastKeyAscii = 0;
volatile int mousePosX = 0, mousePosY = 0, mouseButtons = 0;
volatile bool mouseClickPending = false;
volatile bool debugSessionActive = false;
volatile bool debugMode = false, debugPaused = false, debugStepRequested = false;
String debugBreakpointsCsv = "";
String debugCallStack[12];
int debugCallDepth = 0;

// Multi-frame WebSocket reassembly buffer for payloads > 1436 bytes
String wsBuffer = "";

String currentFileName = "NONAME00.CPP";
String sourceCode = "";

// --- WebSocket Helpers ---
void dosPrint(const String& txt) {
  ws.textAll("OUT:" + txt);
  Serial.print(txt);
}

void dosCmd(const String& cmd) {
  ws.textAll("CMD:" + cmd);
}

// --- FPGA SPI Bridge ---
uint8_t fpgaXferReg(uint8_t addr, uint8_t val, bool isWrite) {
  uint16_t frame = ((isWrite ? 1 : 0) << 15) | ((addr & 0x7F) << 8) | val;
  uint16_t resp = SPI.transfer16(frame);
  return (uint8_t)(resp & 0xFF);
}

// --- Wi-Fi AP + STA + NAPT Internet Bridge ---
void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    Serial.printf("STA Disconnected, reason code: %d\n", info.wifi_sta_disconnected.reason);
  }
}

void setupWiFiBridge() {
  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);

  // Clear any stale STA session before connecting
  WiFi.disconnect(true, true);
  delay(100);

  IPAddress apIP(192, 168, 42, 1);
  IPAddress netMask(255, 255, 255, 0);
  WiFi.softAPConfig(apIP, apIP, netMask);
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(100);

  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  WiFi.begin(STA_SSID, STA_PASS);
  Serial.print("Connecting to upstream Wi-Fi: ");
  Serial.println(STA_SSID);

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("STA Connected! IP: %s | GW: %s | DNS: %s | Ch: %d\n",
                  WiFi.localIP().toString().c_str(),
                  WiFi.gatewayIP().toString().c_str(),
                  WiFi.dnsIP(0).toString().c_str(),
                  WiFi.channel());

    esp_netif_t* ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (ap_netif != nullptr) {
      esp_netif_dns_info_t dns_info;
      IPAddress upstreamDns = WiFi.dnsIP(0);
      if (upstreamDns == IPAddress(0, 0, 0, 0)) {
        upstreamDns = IPAddress(8, 8, 8, 8);
      }
      dns_info.ip.u_addr.ip4.addr = (uint32_t)upstreamDns;
      dns_info.ip.type = ESP_IPADDR_TYPE_V4;

      esp_netif_dhcps_stop(ap_netif);
      dhcps_offer_t dhcps_dns_value = OFFER_DNS;
      esp_netif_dhcps_option(ap_netif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER,
                             &dhcps_dns_value, sizeof(dhcps_dns_value));
      esp_netif_set_dns_info(ap_netif, ESP_NETIF_DNS_MAIN, &dns_info);
      esp_netif_dhcps_start(ap_netif);

      esp_err_t err = esp_netif_napt_enable(ap_netif);
      Serial.printf("NAPT enable result: %s (%d)\n", esp_err_to_name(err), err);
    }
  } else {
    Serial.printf("STA NOT connected! WiFi.status() = %d\n", WiFi.status());
  }

  Serial.print("TURBO-CPP AP IP: ");
  Serial.println(WiFi.softAPIP());
}

// --- Enhanced Embedded C++ Subset Interpreter + BGI Graphics + Syntax Validator ---
#define MAX_VARS 96
#define MAX_ARRAYS 16
#define MAX_FUNCS 24
#define MAX_TYPES 12
#define MAX_FIELDS 12
#define MAX_METHODS 12
#define VMEM_SIZE 1024
#define VPTR_BASE 0x100000L

struct CField {
  String name;
  int offset;
};

struct CMethod {
  String name;
  String params[6];
  int paramCount;
  int bodyStart;
  int bodyEnd;
  bool isCtor;
};

struct CTypeDef {
  String name;
  bool isClass;
  CField fields[MAX_FIELDS];
  int fieldCount;
  int totalSlots;
  CMethod methods[MAX_METHODS];
  int methodCount;
};

struct CVar {
  String name;
  long val;
  int scope;
  int typeIdx;
  bool isPtr;
  int pointeeType;
  bool isConst;
};

struct CArray {
  String name;
  int baseSlot;
  int size;
  int stride;
  int scope;
  int typeIdx;
};

struct CFunc {
  String name;
  String params[6];
  bool paramIsPtr[6];
  int paramCount;
  int bodyStart;
  int bodyEnd;
};

class MiniCInterpreter {
  const char* src;
  int len;
  int pos;
  int currentLine;
  int currentScope;
  bool returning;
  bool loopBreak = false;
  bool loopContinue = false;
  long returnVal;

  bool dryRun;
  bool hasError;
  String compileErrMsg;
  int compileErrLine;

  long vmem[VMEM_SIZE];
  int vmemUsed;
  int varSlotMap[MAX_VARS];
  bool hasVarSlot[MAX_VARS];

  CTypeDef types[MAX_TYPES];
  int typeCount;

  CVar vars[MAX_VARS];
  int varCount;
  CArray arrays[MAX_ARRAYS];
  int arrayCount;
  CFunc funcs[MAX_FUNCS];
  int funcCount;

  long currentThisAddr;
  int currentThisType;

  void resetArena() {
    vmemUsed = 0;
    for (int i = 0; i < MAX_VARS; i++) {
      varSlotMap[i] = 0;
      hasVarSlot[i] = false;
    }
  }

  int allocSlots(int count) {
    if (count <= 0) count = 1;
    if (vmemUsed + count > VMEM_SIZE) {
      fail("Out of virtual memory (VMEM_SIZE exceeded)");
      return 0;
    }
    int base = vmemUsed;
    for (int i = 0; i < count; i++) vmem[base + i] = 0;
    vmemUsed += count;
    return base;
  }

  static bool isVPtr(long addr) {
    return addr >= VPTR_BASE && addr < (VPTR_BASE + VMEM_SIZE);
  }

  static int vptrToSlot(long addr) {
    return (int)(addr - VPTR_BASE);
  }

  static long slotToVPtr(int slot) {
    return VPTR_BASE + (long)slot;
  }

  long vmemRead(long addr) {
    if (!isVPtr(addr)) {
      fail("Invalid pointer dereference");
      return 0;
    }
    return vmem[vptrToSlot(addr)];
  }

  void vmemWrite(long addr, long val) {
    if (dryRun || hasError) return;
    if (!isVPtr(addr)) {
      fail("Invalid pointer write");
      return;
    }
    vmem[vptrToSlot(addr)] = val;
  }

  void fail(const String& msg, int lineOverride = -1) {
    if (!hasError) {
      hasError = true;
      compileErrMsg = msg;
      compileErrLine = (lineOverride > 0) ? lineOverride : currentLine;
    }
  }

  void skipWS() {
    while (pos < len) {
      if (src[pos] == '\n') { currentLine++; pos++; }
      else if (isspace(src[pos])) { pos++; }
      else if (src[pos] == '/' && src[pos + 1] == '/') {
        while (pos < len && src[pos] != '\n') pos++;
      } else if (src[pos] == '/' && src[pos + 1] == '*') {
        pos += 2;
        while (pos < len && !(src[pos] == '*' && src[pos + 1] == '/')) {
          if (src[pos] == '\n') currentLine++;
          pos++;
        }
        if (pos < len) pos += 2;
      } else if (src[pos] == '#') {
        while (pos < len && src[pos] != '\n') pos++;
      } else {
        break;
      }
    }
  }

  bool match(const char* kw) {
    skipWS();
    int klen = strlen(kw);
    if (strncmp(&src[pos], kw, klen) == 0 && !isalnum(src[pos + klen]) && src[pos + klen] != '_') {
      pos += klen;
      return true;
    }
    return false;
  }

  bool matchChar(char c) {
    skipWS();
    if (pos < len && src[pos] == c) { pos++; return true; }
    return false;
  }

  bool expectChar(char c, const String& errMsg) {
    int lineBefore = currentLine;
    skipWS();
    if (pos < len && src[pos] == c) { pos++; return true; }
    fail(errMsg, lineBefore);
    return false;
  }

  String parseIdent() {
    skipWS();
    String id = "";
    if (pos < len && (isalpha(src[pos]) || src[pos] == '_')) {
      while (pos < len && (isalnum(src[pos]) || src[pos] == '_')) id += src[pos++];
    }
    return id;
  }

  int findType(const String& name) {
    for (int i = 0; i < typeCount; i++) {
      if (types[i].name == name) return i;
    }
    return -1;
  }

  int findFieldOffset(int typeIdx, const String& fieldName) {
    if (typeIdx < 0 || typeIdx >= typeCount) return -1;
    CTypeDef& td = types[typeIdx];
    for (int i = 0; i < td.fieldCount; i++) {
      if (td.fields[i].name == fieldName) return td.fields[i].offset;
    }
    return -1;
  }

  CMethod* findMethod(int typeIdx, const String& methodName, int argc = -1) {
    if (typeIdx < 0 || typeIdx >= typeCount) return nullptr;
    CTypeDef& td = types[typeIdx];
    CMethod* fallback = nullptr;
    for (int i = 0; i < td.methodCount; i++) {
      if (td.methods[i].name == methodName) {
        if (argc < 0 || td.methods[i].paramCount == argc) return &td.methods[i];
        if (!fallback) fallback = &td.methods[i];
      }
    }
    return fallback;
  }

  int findVarIndex(const String& name) {
    for (int i = varCount - 1; i >= 0; i--) {
      if (vars[i].name == name) return i;
    }
    return -1;
  }

  bool varExists(const String& name) {
    if (name == "endl") return true;
    if (findVarIndex(name) >= 0) return true;
    if (currentThisType >= 0 && findFieldOffset(currentThisType, name) >= 0) return true;
    return false;
  }

  long getVar(const String& name) {
    if (name == "endl") return (long)'\n';
    int idx = findVarIndex(name);
    if (idx >= 0) return vars[idx].val;
    if (currentThisType >= 0 && isVPtr(currentThisAddr)) {
      int off = findFieldOffset(currentThisType, name);
      if (off >= 0) return vmem[vptrToSlot(currentThisAddr) + off];
    }
    return 0;
  }

  void setVar(const String& name, long val, bool createLocal = false, int typeIdx = -1,
              bool isPtr = false, int pointeeType = -1, bool isConst = false) {
    if (!createLocal) {
      int idx = findVarIndex(name);
      if (idx >= 0) {
        if (vars[idx].isConst) { fail("Cannot modify const '" + name + "'"); return; }
        if (!dryRun) {
          vars[idx].val = val;
          if (!vars[idx].isPtr && vars[idx].typeIdx < 0 && hasVarSlot[idx]) {
            vmem[varSlotMap[idx]] = val;
          }
        }
        return;
      }
      if (currentThisType >= 0 && isVPtr(currentThisAddr)) {
        int off = findFieldOffset(currentThisType, name);
        if (off >= 0) {
          if (!dryRun) vmem[vptrToSlot(currentThisAddr) + off] = val;
          return;
        }
      }
    }
    if (varCount < MAX_VARS) {
      int newIdx = varCount++;
      vars[newIdx] = {name, val, currentScope, typeIdx, isPtr, pointeeType, isConst};
      hasVarSlot[newIdx] = false;
      varSlotMap[newIdx] = 0;
    }
  }

  long getVarAddr(const String& name) {
    int idx = findVarIndex(name);
    if (idx >= 0) {
      if (vars[idx].typeIdx >= 0 && !vars[idx].isPtr && isVPtr(vars[idx].val)) {
        return vars[idx].val;
      }
      if (!hasVarSlot[idx]) {
        int s = allocSlots(1);
        vmem[s] = vars[idx].val;
        varSlotMap[idx] = s;
        hasVarSlot[idx] = true;
      } else {
        vmem[varSlotMap[idx]] = vars[idx].val;
      }
      return slotToVPtr(varSlotMap[idx]);
    }
    if (currentThisType >= 0 && isVPtr(currentThisAddr)) {
      int off = findFieldOffset(currentThisType, name);
      if (off >= 0) return currentThisAddr + off;
    }
    return 0;
  }

  void popScope(int targetScope) {
    while (varCount > 0 && vars[varCount - 1].scope > targetScope) {
      hasVarSlot[varCount - 1] = false;
      varCount--;
    }
    for (int i = arrayCount - 1; i >= 0; i--) {
      if (arrays[i].scope > targetScope) arrayCount--;
    }
  }

  CArray* getArray(const String& name) {
    for (int i = arrayCount - 1; i >= 0; i--) {
      if (arrays[i].name == name) return &arrays[i];
    }
    return nullptr;
  }

  bool isBuiltinFunc(const String& id) {
    return (id == "fpga_peek" || id == "fpga_xfer" || id == "inportb" ||
            id == "millis" || id == "rand" || id == "abs" ||
            id == "kbhit" || id == "getch" || id == "mousex" || id == "mousey" || id == "mouseclick");
  }

  bool isUserFunc(const String& id) {
    for (int i = 0; i < funcCount; i++) {
      if (funcs[i].name == id) return true;
    }
    return false;
  }

  int findMatchingBrace(int openPos) {
    int depth = 1;
    int p = openPos;
    while (p < len && depth > 0) {
      if (src[p] == '"') {
        p++;
        while (p < len && src[p] != '"') {
          if (src[p] == '\\') p++;
          p++;
        }
      } else if (src[p] == '{') depth++;
      else if (src[p] == '}') depth--;
      p++;
    }
    return p;
  }

  void parseEnumDef() {
    parseIdent();
    if (!expectChar('{', "Expected '{' in enum definition")) return;
    long nextVal = 0;
    while (!hasError) {
      skipWS();
      if (matchChar('}')) break;
      String ename = parseIdent();
      if (ename.length() == 0) { fail("Expected enumerator identifier"); return; }
      if (matchChar('=')) nextVal = evalExpr();
      setVar(ename, nextVal++, true, -1, false, -1, true);
      if (!matchChar(',')) {
        expectChar('}', "Expected '}' at end of enum");
        break;
      }
    }
    expectChar(';', "Missing ';' after enum definition");
  }

  void parseStructOrClassDef(bool isClass) {
    String tname = parseIdent();
    if (tname.length() == 0) { fail("Expected type name"); return; }
    if (!expectChar('{', "Expected '{' in struct/class definition")) return;
    if (typeCount >= MAX_TYPES) { fail("Too many struct/class definitions"); return; }

    CTypeDef& td = types[typeCount++];
    td.name = tname;
    td.isClass = isClass;
    td.fieldCount = 0;
    td.totalSlots = 0;
    td.methodCount = 0;

    while (!hasError) {
      skipWS();
      if (matchChar('}')) break;
      if (match("public") || match("private") || match("protected")) {
        matchChar(':');
        continue;
      }

      int savedCtor = pos;
      String maybeCtor = parseIdent();
      if (maybeCtor == tname && matchChar('(')) {
        if (td.methodCount < MAX_METHODS) {
          CMethod& m = td.methods[td.methodCount++];
          m.name = tname;
          m.isCtor = true;
          m.paramCount = 0;
          skipWS();
          if (!matchChar(')')) {
            do {
              if (!match("int") && !match("long") && !match("char") && !match("bool")) {
                fail("Invalid constructor parameter in '" + tname + "'");
                return;
              }
              while (matchChar('*')) {}
              String pn = parseIdent();
              if (pn.length() > 0 && m.paramCount < 6) m.params[m.paramCount++] = pn;
            } while (matchChar(','));
            expectChar(')', "Missing ')' in constructor");
          }
          if (expectChar('{', "Expected '{' for constructor body")) {
            m.bodyStart = pos;
            int endB = findMatchingBrace(pos);
            m.bodyEnd = endB - 1;
            pos = endB;
          }
        }
        continue;
      }
      pos = savedCtor;

      if (match("void") || match("int") || match("long") || match("char") || match("bool")) {
        while (matchChar('*')) {}
        String memberName = parseIdent();
        if (memberName.length() == 0) { fail("Expected member name"); return; }
        if (matchChar('(')) {
          if (td.methodCount < MAX_METHODS) {
            CMethod& m = td.methods[td.methodCount++];
            m.name = memberName;
            m.isCtor = false;
            m.paramCount = 0;
            skipWS();
            if (!matchChar(')')) {
              do {
                if (match("int") || match("long") || match("char") || match("bool") || match("void")) {
                  while (matchChar('*')) {}
                  String pn = parseIdent();
                  if (pn.length() > 0 && m.paramCount < 6) m.params[m.paramCount++] = pn;
                } else {
                  fail("Invalid parameter in method '" + memberName + "'");
                  return;
                }
              } while (matchChar(','));
              expectChar(')', "Missing ')' in method parameters");
            }
            if (expectChar('{', "Expected '{' for method body")) {
              m.bodyStart = pos;
              int endB = findMatchingBrace(pos);
              m.bodyEnd = endB - 1;
              pos = endB;
            }
          } else {
            fail("Too many methods in type");
            return;
          }
        } else {
          bool firstField = true;
          do {
            while (matchChar('*')) {}
            String fn = firstField ? memberName : parseIdent();
            firstField = false;
            if (fn.length() == 0) { fail("Expected field name"); return; }
            if (td.fieldCount < MAX_FIELDS) {
              td.fields[td.fieldCount++] = {fn, td.totalSlots++};
            }
          } while (matchChar(','));
          expectChar(';', "Missing ';' after field declaration");
        }
      } else {
        fail("Unexpected token in struct/class body");
        return;
      }
    }
    expectChar(';', "Missing ';' after struct/class definition");
  }

  long invokeUserFunc(const CFunc& fn, int argc, const long* args) {
    int savedPos = pos;
    int savedScope = currentScope;
    long savedThisAddr = currentThisAddr;
    int savedThisType = currentThisType;
    currentThisAddr = -1;
    currentThisType = -1;
    currentScope++;
    for (int p = 0; p < fn.paramCount; p++) {
      setVar(fn.params[p], (p < argc) ? args[p] : 0, true, -1, fn.paramIsPtr[p], -1, false);
    }
    pos = fn.bodyStart;
    returning = false;
    returnVal = 0;
    if (debugCallDepth < 12) debugCallStack[debugCallDepth++] = fn.name;
    execBlock(fn.bodyEnd);
    if (debugCallDepth > 0) debugCallDepth--;
    long res = returnVal;
    returning = false;
    popScope(savedScope);
    currentScope = savedScope;
    currentThisAddr = savedThisAddr;
    currentThisType = savedThisType;
    pos = savedPos;
    return res;
  }

  long invokeMethod(int typeIdx, long instAddr, const CMethod& m, int argc, const long* args) {
    int savedPos = pos;
    int savedScope = currentScope;
    long savedThisAddr = currentThisAddr;
    int savedThisType = currentThisType;
    currentThisAddr = instAddr;
    currentThisType = typeIdx;
    currentScope++;
    for (int p = 0; p < m.paramCount; p++) {
      setVar(m.params[p], (p < argc) ? args[p] : 0, true);
    }
    pos = m.bodyStart;
    returning = false;
    returnVal = 0;
    if (debugCallDepth < 12) debugCallStack[debugCallDepth++] = types[typeIdx].name + "::" + m.name;
    execBlock(m.bodyEnd);
    if (debugCallDepth > 0) debugCallDepth--;
    long res = returnVal;
    returning = false;
    popScope(savedScope);
    currentScope = savedScope;
    currentThisAddr = savedThisAddr;
    currentThisType = savedThisType;
    pos = savedPos;
    return res;
  }

  long evalPrimary() {
    skipWS();
    if (matchChar('(')) {
      long v = evalExpr();
      expectChar(')', "Missing ')' in expression");
      return v;
    }
    if (matchChar('-')) return -evalPrimary();
    if (matchChar('+')) return evalPrimary();
    if (matchChar('!')) return !evalPrimary();
    if (matchChar('~')) return ~evalPrimary();

    if (src[pos] == '+' && src[pos + 1] == '+') {
      pos += 2;
      String id = parseIdent();
      if (id.length() == 0) { fail("Expected identifier after '++'"); return 0; }
      if (matchChar('[')) {
        long idx = evalExpr();
        expectChar(']', "Missing ']' in ++ expression");
        CArray* arr = getArray(id);
        if (!arr) { fail("Undefined array '" + id + "'"); return 0; }
        if (dryRun) return 0;
        if (idx >= 0 && idx < arr->size) {
          int slot = arr->baseSlot + (int)idx * arr->stride;
          return ++vmem[slot];
        }
        return 0;
      }
      if (!varExists(id)) { fail("Undefined symbol '" + id + "'"); return 0; }
      long v = getVar(id) + 1;
      if (!dryRun) setVar(id, v);
      return v;
    }
    if (src[pos] == '-' && src[pos + 1] == '-') {
      pos += 2;
      String id = parseIdent();
      if (id.length() == 0) { fail("Expected identifier after '--'"); return 0; }
      if (matchChar('[')) {
        long idx = evalExpr();
        expectChar(']', "Missing ']' in -- expression");
        CArray* arr = getArray(id);
        if (!arr) { fail("Undefined array '" + id + "'"); return 0; }
        if (dryRun) return 0;
        if (idx >= 0 && idx < arr->size) {
          int slot = arr->baseSlot + (int)idx * arr->stride;
          return --vmem[slot];
        }
        return 0;
      }
      if (!varExists(id)) { fail("Undefined symbol '" + id + "'"); return 0; }
      long v = getVar(id) - 1;
      if (!dryRun) setVar(id, v);
      return v;
    }

    if (match("new")) {
      int tidx = -1;
      if (!match("int") && !match("long") && !match("char") && !match("bool")) {
        String tname = parseIdent();
        tidx = findType(tname);
        if (tidx < 0) { fail("Unknown type '" + tname + "' after new"); return 0; }
      }
      int count = 1;
      bool isArrAlloc = false;
      if (matchChar('[')) {
        count = (int)evalExpr();
        expectChar(']', "Missing ']' in new[]");
        isArrAlloc = true;
      }
      long ctorArgs[8];
      int ctorArgc = 0;
      if (!isArrAlloc && matchChar('(')) {
        skipWS();
        if (!matchChar(')')) {
          do {
            if (ctorArgc < 8) ctorArgs[ctorArgc++] = evalExpr();
          } while (matchChar(','));
          expectChar(')', "Missing ')' in new constructor");
        }
      }
      if (dryRun) return VPTR_BASE;
      int slotsPerElem = (tidx >= 0) ? types[tidx].totalSlots : 1;
      int base = allocSlots(slotsPerElem * max(1, count));
      long addr = slotToVPtr(base);
      if (!isArrAlloc && tidx >= 0) {
        CMethod* ctor = findMethod(tidx, types[tidx].name, ctorArgc);
        if (ctor && ctor->isCtor) invokeMethod(tidx, addr, *ctor, ctorArgc, ctorArgs);
      }
      return addr;
    }

    if (src[pos] == '&' && src[pos + 1] != '&') {
      pos++;
      String id = parseIdent();
      if (id.length() == 0) { fail("Expected identifier after '&'"); return 0; }
      if (matchChar('[')) {
        long idx = evalExpr();
        expectChar(']', "Missing ']' in '&' expression");
        CArray* arr = getArray(id);
        if (!arr) { fail("Undefined array '" + id + "'"); return 0; }
        return slotToVPtr(arr->baseSlot + (int)idx * arr->stride);
      }
      if (!varExists(id)) { fail("Undefined symbol '" + id + "'"); return 0; }
      return dryRun ? VPTR_BASE : getVarAddr(id);
    }

    if (src[pos] == '*' && src[pos + 1] != '=') {
      pos++;
      long addr = evalPrimary();
      if (dryRun) return 0;
      return vmemRead(addr);
    }

    if (match("sizeof")) {
      expectChar('(', "sizeof missing '('");
      String t = parseIdent();
      int tidx = findType(t);
      long sz = 4;
      if (tidx >= 0) sz = types[tidx].totalSlots;
      else if (t == "char" || t == "bool") sz = 1;
      else if (t == "int" || t == "long") sz = 4;
      while (pos < len && src[pos] != ')') pos++;
      expectChar(')', "sizeof missing ')'");
      return sz;
    }

    if (match("true")) return 1;
    if (match("false")) return 0;
    if (match("nullptr") || match("NULL")) return 0;

    if (src[pos] == '\'') {
      pos++;
      long ch = (pos < len) ? src[pos++] : 0;
      if (ch == '\\' && pos < len) {
        char esc = src[pos++];
        ch = (esc == 'n') ? '\n' : (esc == 't') ? '\t' : (esc == '0') ? 0 : esc;
      }
      if (src[pos] == '\'') pos++;
      else fail("Unterminated character constant");
      return ch;
    }

    if (isdigit(src[pos])) {
      if (src[pos] == '0' && (src[pos + 1] == 'x' || src[pos + 1] == 'X')) {
        pos += 2;
        if (!isxdigit(src[pos])) fail("Invalid hexadecimal constant");
        long hexVal = 0;
        while (isxdigit(src[pos])) {
          char c = toupper(src[pos++]);
          hexVal = hexVal * 16 + (isdigit(c) ? c - '0' : c - 'A' + 10);
        }
        return hexVal;
      }
      long num = 0;
      while (isdigit(src[pos])) num = num * 10 + (src[pos++] - '0');
      if (isalpha(src[pos])) fail("Invalid numeric suffix");
      return num;
    }

    String id = parseIdent();
    if (id.length() == 0) {
      fail("Expression syntax error");
      return 0;
    }

    if (matchChar('(')) {
      long args[8];
      int argc = 0;
      skipWS();
      if (!matchChar(')')) {
        do {
          if (argc < 8) args[argc++] = evalExpr();
        } while (matchChar(','));
        expectChar(')', "Function call missing ')'");
      }

      if (!isBuiltinFunc(id) && !isUserFunc(id)) {
        fail("Call to undefined function '" + id + "'");
        return 0;
      }

      if (dryRun) return 0;

      if (id == "kbhit") return (lastKeyAscii != 0) ? 1 : 0;
      if (id == "getch") {
        while (lastKeyAscii == 0 && !breakFlag) delay(10);
        int k = lastKeyAscii; lastKeyAscii = 0; return k;
      }
      if (id == "mousex") return mousePosX;
      if (id == "mousey") return mousePosY;
      if (id == "mouseclick") { bool clicked = mouseClickPending; mouseClickPending = false; return clicked ? 1 : 0; }
      if (id == "fpga_peek" && argc >= 1) {
        uint8_t a = args[0] & 0x0F;
        fpgaRegs[a] = fpgaXferReg(a, 0, false);
        return fpgaRegs[a];
      }
      if (id == "fpga_xfer" && argc >= 1) return SPI.transfer((uint8_t)args[0]);
      if (id == "inportb" && argc >= 1) { pinMode(args[0], INPUT); return digitalRead(args[0]); }
      if (id == "millis") return (long)millis();
      if (id == "rand") return random(0, 32767);
      if (id == "abs" && argc >= 1) return abs(args[0]);

      for (int i = 0; i < funcCount; i++) {
        if (funcs[i].name == id) return invokeUserFunc(funcs[i], argc, args);
      }
      return 0;
    }

    if (matchChar('[')) {
      long idx = evalExpr();
      expectChar(']', "Missing ']' in array subscript");
      CArray* arr = getArray(id);
      if (!arr) { fail("Undefined symbol '" + id + "'"); return 0; }
      skipWS();
      if (src[pos] == '+' && src[pos + 1] == '+') {
        pos += 2;
        if (dryRun || idx < 0 || idx >= arr->size) return 0;
        int slot = arr->baseSlot + (int)idx * arr->stride;
        long oldV = vmem[slot];
        vmem[slot] = oldV + 1;
        return oldV;
      }
      if (src[pos] == '-' && src[pos + 1] == '-') {
        pos += 2;
        if (dryRun || idx < 0 || idx >= arr->size) return 0;
        int slot = arr->baseSlot + (int)idx * arr->stride;
        long oldV = vmem[slot];
        vmem[slot] = oldV - 1;
        return oldV;
      }
      if (dryRun) return 0;
      if (idx >= 0 && idx < arr->size) {
        int slot = arr->baseSlot + (int)idx * arr->stride;
        if (arr->typeIdx >= 0) return slotToVPtr(slot);
        return vmem[slot];
      }
      return 0;
    }

    skipWS();
    if ((src[pos] == '.' || (src[pos] == '-' && src[pos + 1] == '>'))) {
      bool isArrow = (src[pos] == '-');
      pos += isArrow ? 2 : 1;
      String member = parseIdent();
      int vidx = findVarIndex(id);
      if (vidx < 0) { fail("Undefined symbol '" + id + "'"); return 0; }

      long baseAddr = vars[vidx].val;
      int tIdx = isArrow ? vars[vidx].pointeeType : vars[vidx].typeIdx;
      if (tIdx < 0) { fail("Member access on non-struct/class '" + id + "'"); return 0; }

      if (matchChar('(')) {
        long args[8];
        int argc = 0;
        skipWS();
        if (!matchChar(')')) {
          do {
            if (argc < 8) args[argc++] = evalExpr();
          } while (matchChar(','));
          expectChar(')', "Method call missing ')'");
        }
        CMethod* m = findMethod(tIdx, member, argc);
        if (!m) { fail("Unknown method '" + member + "'"); return 0; }
        if (dryRun) return 0;
        return invokeMethod(tIdx, baseAddr, *m, argc, args);
      }

      int off = findFieldOffset(tIdx, member);
      if (off < 0) { fail("Unknown member '" + member + "'"); return 0; }
      skipWS();
      if (src[pos] == '+' && src[pos + 1] == '+') {
        pos += 2;
        if (dryRun || !isVPtr(baseAddr)) return 0;
        int slot = vptrToSlot(baseAddr) + off;
        long oldV = vmem[slot];
        vmem[slot] = oldV + 1;
        return oldV;
      }
      if (src[pos] == '-' && src[pos + 1] == '-') {
        pos += 2;
        if (dryRun || !isVPtr(baseAddr)) return 0;
        int slot = vptrToSlot(baseAddr) + off;
        long oldV = vmem[slot];
        vmem[slot] = oldV - 1;
        return oldV;
      }
      if (dryRun || !isVPtr(baseAddr)) return 0;
      return vmem[vptrToSlot(baseAddr) + off];
    }

    if (!varExists(id)) {
      fail("Undefined symbol '" + id + "'");
      return 0;
    }

    skipWS();
    if (src[pos] == '+' && src[pos + 1] == '+') {
      pos += 2; long v = getVar(id); if (!dryRun) setVar(id, v + 1); return v;
    }
    if (src[pos] == '-' && src[pos + 1] == '-') {
      pos += 2; long v = getVar(id); if (!dryRun) setVar(id, v - 1); return v;
    }

    return getVar(id);
  }

  long evalMul() {
    long v = evalPrimary();
    while (!hasError) {
      skipWS();
      if (src[pos] == '*' && src[pos + 1] != '=') { pos++; long r = evalPrimary(); if (!dryRun) v *= r; }
      else if (src[pos] == '/' && src[pos + 1] != '=') {
        pos++; long d = evalPrimary(); if (!dryRun) v = (d != 0) ? v / d : 0;
      } else if (src[pos] == '%' && src[pos + 1] != '=') {
        pos++; long d = evalPrimary(); if (!dryRun) v = (d != 0) ? v % d : 0;
      } else break;
    }
    return v;
  }

  long evalAdd() {
    long v = evalMul();
    while (!hasError) {
      skipWS();
      if (src[pos] == '+' && src[pos + 1] != '+' && src[pos + 1] != '=') {
        pos++; long r = evalMul();
        if (!dryRun) v += r;
      } else if (src[pos] == '-' && src[pos + 1] != '-' && src[pos + 1] != '=' && src[pos + 1] != '>') {
        pos++; long r = evalMul();
        if (!dryRun) v -= r;
      } else break;
    }
    return v;
  }

  long evalShift() {
    long v = evalAdd();
    while (!hasError) {
      skipWS();
      if (src[pos] == '<' && src[pos + 1] == '<') { pos += 2; long r = evalAdd(); if (!dryRun) v <<= r; }
      else if (src[pos] == '>' && src[pos + 1] == '>') { pos += 2; long r = evalAdd(); if (!dryRun) v >>= r; }
      else break;
    }
    return v;
  }

  long evalRel() {
    long v = evalShift();
    while (!hasError) {
      skipWS();
      if (src[pos] == '<' && src[pos + 1] == '=') { pos += 2; v = (v <= evalShift()); }
      else if (src[pos] == '>' && src[pos + 1] == '=') { pos += 2; v = (v >= evalShift()); }
      else if (src[pos] == '<' && src[pos + 1] != '<') { pos++; v = (v < evalShift()); }
      else if (src[pos] == '>' && src[pos + 1] != '>') { pos++; v = (v > evalShift()); }
      else break;
    }
    return v;
  }

  long evalEq() {
    long v = evalRel();
    while (!hasError) {
      skipWS();
      if (src[pos] == '=' && src[pos + 1] == '=') { pos += 2; v = (v == evalRel()); }
      else if (src[pos] == '!' && src[pos + 1] == '=') { pos += 2; v = (v != evalRel()); }
      else break;
    }
    return v;
  }

  long evalBitAnd() {
    long v = evalEq();
    while (!hasError) {
      skipWS();
      if (src[pos] == '&' && src[pos + 1] != '&') { pos++; v &= evalEq(); }
      else break;
    }
    return v;
  }

  long evalBitXor() {
    long v = evalBitAnd();
    while (!hasError) {
      skipWS();
      if (src[pos] == '^') { pos++; v ^= evalBitAnd(); }
      else break;
    }
    return v;
  }

  long evalBitOr() {
    long v = evalBitXor();
    while (!hasError) {
      skipWS();
      if (src[pos] == '|' && src[pos + 1] != '|') { pos++; v |= evalBitXor(); }
      else break;
    }
    return v;
  }

  long evalAnd() {
    long v = evalBitOr();
    while (!hasError) {
      skipWS();
      if (src[pos] == '&' && src[pos + 1] == '&') { pos += 2; long r = evalBitOr(); v = (r && v); }
      else break;
    }
    return v;
  }

  long evalOr() {
    long v = evalAnd();
    while (!hasError) {
      skipWS();
      if (src[pos] == '|' && src[pos + 1] == '|') { pos += 2; long r = evalAnd(); v = (r || v); }
      else break;
    }
    return v;
  }

  long evalTernary() {
    long cond = evalOr();
    skipWS();
    if (!hasError && matchChar('?')) {
      long tVal = evalExpr();
      expectChar(':', "Expected ':' in ternary expression");
      long fVal = evalExpr();
      return cond ? tVal : fVal;
    }
    return cond;
  }

  long evalExpr() {
    return evalTernary();
  }

  String parseStringLiteral() {
    skipWS();
    String out = "";
    if (src[pos] == '"') {
      pos++;
      while (pos < len && src[pos] != '"' && src[pos] != '\n') {
        if (src[pos] == '\\' && pos + 1 < len) {
          pos++;
          char c = src[pos++];
          if (c == 'n') out += '\n';
          else if (c == 't') out += '\t';
          else if (c == 'r') out += '\r';
          else out += c;
        } else {
          out += src[pos++];
        }
      }
      if (src[pos] == '"') pos++;
      else fail("Unterminated string literal");
    } else {
      fail("Expected string literal");
    }
    return out;
  }

  void handlePrintf() {
    expectChar('(', "printf missing '('");
    String fmt = parseStringLiteral();
    long args[10];
    String strArgs[10];
    bool isStr[10] = {false};
    int argc = 0;

    while (matchChar(',')) {
      skipWS();
      if (src[pos] == '"') {
        strArgs[argc] = parseStringLiteral();
        isStr[argc] = true;
      } else {
        args[argc] = evalExpr();
      }
      argc++;
    }
    expectChar(')', "printf missing ')'");
    expectChar(';', "Statement missing ;");
    if (dryRun || hasError) return;

    String out = "";
    int argIdx = 0;
    for (size_t i = 0; i < fmt.length(); i++) {
      if (fmt[i] == '%' && i + 1 < fmt.length()) {
        i++;
        String widthSpec = "";
        while (isdigit(fmt[i]) && i < fmt.length()) widthSpec += fmt[i++];
        char spec = fmt[i];
        if (spec == '%') { out += '%'; continue; }
        if (argIdx < argc) {
          char buf[32];
          if (spec == 'd' || spec == 'i') {
            sprintf(buf, "%ld", args[argIdx]);
            out += buf;
          } else if (spec == 'x') {
            String f = "%" + widthSpec + "lx";
            sprintf(buf, f.c_str(), args[argIdx]);
            out += buf;
          } else if (spec == 'X') {
            String f = "%" + widthSpec + "lX";
            sprintf(buf, f.c_str(), args[argIdx]);
            out += buf;
          } else if (spec == 'c') {
            out += (char)args[argIdx];
          } else if (spec == 's' && isStr[argIdx]) {
            out += strArgs[argIdx];
          }
          argIdx++;
        }
      } else {
        out += fmt[i];
      }
    }
    dosPrint(out);
  }

  void handleCout() {
    while (!hasError) {
      skipWS();
      if (src[pos] == '<' && src[pos + 1] == '<') {
        pos += 2;
        skipWS();
        if (src[pos] == '"') {
          String s = parseStringLiteral();
          if (!dryRun) dosPrint(s);
        } else if (match("endl")) {
          if (!dryRun) dosPrint("\n");
        } else {
          long v = evalExpr();
          if (!dryRun) dosPrint(String(v));
        }
      } else {
        break;
      }
    }
    expectChar(';', "Statement missing ;");
  }

  void handleScanf() {
    expectChar('(', "scanf missing '('");
    parseStringLiteral();
    expectChar(',', "scanf missing ','");
    expectChar('&', "scanf requires '&' address operator");
    String vName = parseIdent();
    if (!varExists(vName)) fail("Undefined symbol '" + vName + "'");
    expectChar(')', "scanf missing ')'");
    expectChar(';', "Statement missing ;");
    if (dryRun || hasError) return;

    waitingForScanf = true;
    dosCmd("INPUT");
    while (waitingForScanf && !breakFlag) delay(10);
    dosCmd("RUN");
    if (!breakFlag && vName.length() > 0) setVar(vName, scanfValue);
  }

  bool debugLineIsBreakpoint(int lineNo) {
    int start = 0;
    while (start < debugBreakpointsCsv.length()) {
      int comma = debugBreakpointsCsv.indexOf(',', start);
      String part = (comma < 0) ? debugBreakpointsCsv.substring(start) : debugBreakpointsCsv.substring(start, comma);
      if (part.toInt() == lineNo) return true;
      if (comma < 0) break;
      start = comma + 1;
    }
    return false;
  }

  void debugCheckpoint(int lineNo) {
    if (dryRun || !debugMode || breakFlag) return;
    if (!debugPaused && !debugLineIsBreakpoint(lineNo) && !debugStepRequested) return;
    debugStepRequested = false;
    debugPaused = true;
    String varsDump = "";
    for (int i = 0; i < varCount; i++) {
      if (vars[i].scope <= currentScope) {
        if (varsDump.length()) varsDump += ",";
        varsDump += vars[i].name + "=" + String(vars[i].val);
      }
    }
    String stackDump = "";
    for (int i = 0; i < debugCallDepth; i++) {
      if (i) stackDump += ">";
      stackDump += debugCallStack[i];
    }
    dosCmd("DBG_PAUSE:" + String(lineNo) + "|" + varsDump + "|" + stackDump);
    while (debugPaused && !breakFlag) { delay(2); yield(); }
  }

  bool tryParseTypePrefix(int& outTypeIdx, bool& outIsPtr, bool& outIsConst) {
    int saved = pos;
    outTypeIdx = -1;
    outIsPtr = false;
    outIsConst = match("const");
    if (match("int") || match("long") || match("char") || match("bool")) {
      outTypeIdx = -1;
    } else {
      String t = parseIdent();
      int tidx = findType(t);
      if (tidx >= 0) {
        outTypeIdx = tidx;
      } else {
        pos = saved;
        return false;
      }
    }
    while (matchChar('*')) outIsPtr = true;
    return true;
  }

  String parseAssignOp() {
    skipWS();
    if (src[pos] == '=' && src[pos + 1] != '=') { pos += 1; return "="; }
    if (strncmp(&src[pos], "+=", 2) == 0) { pos += 2; return "+="; }
    if (strncmp(&src[pos], "-=", 2) == 0) { pos += 2; return "-="; }
    if (strncmp(&src[pos], "*=", 2) == 0) { pos += 2; return "*="; }
    if (strncmp(&src[pos], "/=", 2) == 0) { pos += 2; return "/="; }
    if (strncmp(&src[pos], "%=", 2) == 0) { pos += 2; return "%="; }
    if (strncmp(&src[pos], "&=", 2) == 0) { pos += 2; return "&="; }
    if (strncmp(&src[pos], "|=", 2) == 0) { pos += 2; return "|="; }
    if (strncmp(&src[pos], "^=", 2) == 0) { pos += 2; return "^="; }
    if (strncmp(&src[pos], "<<=", 3) == 0) { pos += 3; return "<<="; }
    if (strncmp(&src[pos], ">>=", 3) == 0) { pos += 3; return ">>="; }
    return "";
  }

  void applyCompoundOp(const String& op, long& lhs, long rhs) {
    if (op == "=") lhs = rhs;
    else if (op == "+=") lhs += rhs;
    else if (op == "-=") lhs -= rhs;
    else if (op == "*=") lhs *= rhs;
    else if (op == "/=") lhs = (rhs != 0) ? (lhs / rhs) : 0;
    else if (op == "%=") lhs = (rhs != 0) ? (lhs % rhs) : 0;
    else if (op == "<<=") lhs <<= rhs;
    else if (op == ">>=") lhs >>= rhs;
    else if (op == "&=") lhs &= rhs;
    else if (op == "|=") lhs |= rhs;
    else if (op == "^=") lhs ^= rhs;
  }

  bool parseDeclarationList() {
    int declTypeIdx = -1;
    bool declIsPtr = false, declIsConst = false;
    if (!tryParseTypePrefix(declTypeIdx, declIsPtr, declIsConst)) return false;

    do {
      bool itemPtr = declIsPtr;
      while (matchChar('*')) itemPtr = true;
      String vName = parseIdent();
      if (vName.length() == 0) { fail("Declaration syntax error"); return true; }

      if (matchChar('[')) {
        int sz = (int)evalExpr();
        expectChar(']', "Array declaration missing ']'");
        int stride = (declTypeIdx >= 0 && !itemPtr) ? types[declTypeIdx].totalSlots : 1;
        int baseSlot = 0;
        if (!dryRun && sz > 0) baseSlot = allocSlots(sz * stride);
        if (arrayCount < MAX_ARRAYS && sz > 0 && sz <= 256) {
          arrays[arrayCount++] = {vName, baseSlot, sz, stride, currentScope, itemPtr ? -1 : declTypeIdx};
        }
        if (matchChar('=') && expectChar('{', "Expected '{' in array initializer")) {
          int idx = 0;
          do {
            long val = evalExpr();
            if (!dryRun && idx < sz) vmem[baseSlot + idx * stride] = val;
            idx++;
          } while (matchChar(','));
          expectChar('}', "Missing '}' in array initializer");
        }
      } else {
        long initVal = 0;
        long instAddr = 0;
        if (declTypeIdx >= 0 && !itemPtr) {
          int slots = types[declTypeIdx].totalSlots;
          int base = dryRun ? 0 : allocSlots(slots);
          instAddr = dryRun ? VPTR_BASE : slotToVPtr(base);
          initVal = instAddr;
        }

        if (declTypeIdx >= 0 && !itemPtr && matchChar('(')) {
          long ctorArgs[8];
          int ctorArgc = 0;
          skipWS();
          if (!matchChar(')')) {
            do {
              if (ctorArgc < 8) ctorArgs[ctorArgc++] = evalExpr();
            } while (matchChar(','));
            expectChar(')', "Missing ')' in constructor arguments");
          }
          if (!dryRun) {
            CMethod* ctor = findMethod(declTypeIdx, types[declTypeIdx].name, ctorArgc);
            if (!ctor) { fail("No matching constructor for '" + types[declTypeIdx].name + "'"); return true; }
            invokeMethod(declTypeIdx, instAddr, *ctor, ctorArgc, ctorArgs);
          }
        } else if (declTypeIdx >= 0 && !itemPtr && !dryRun) {
          CMethod* defCtor = findMethod(declTypeIdx, types[declTypeIdx].name, 0);
          if (defCtor && defCtor->isCtor) invokeMethod(declTypeIdx, instAddr, *defCtor, 0, nullptr);
        }

        if (matchChar('=')) initVal = evalExpr();
        int pointee = itemPtr ? declTypeIdx : -1;
        int instType = (!itemPtr && declTypeIdx >= 0) ? declTypeIdx : -1;
        setVar(vName, initVal, true, instType, itemPtr, pointee, declIsConst);
      }
    } while (matchChar(','));
    expectChar(';', "Declaration missing ;");
    return true;
  }

  void handleSwitch() {
    expectChar('(', "switch missing '('");
    long swVal = evalExpr();
    expectChar(')', "switch missing ')'");
    expectChar('{', "switch missing '{'");
    int endSwitch = findMatchingBrace(pos);

    if (dryRun) {
      execBlock(endSwitch - 1);
      pos = endSwitch;
      return;
    }

    int targetPos = -1;
    int defaultPos = -1;
    int scan = pos;
    int depth = 0;
    while (scan < endSwitch - 1) {
      if (src[scan] == '"') {
        scan++;
        while (scan < endSwitch && src[scan] != '"') { if (src[scan] == '\\') scan++; scan++; }
        scan++;
        continue;
      }
      if (src[scan] == '{') { depth++; scan++; continue; }
      if (src[scan] == '}') { depth--; scan++; continue; }
      if (depth == 0) {
        if (strncmp(&src[scan], "case", 4) == 0 && !isalnum(src[scan + 4]) && src[scan + 4] != '_') {
          int savedP = pos;
          pos = scan + 4;
          long cVal = evalExpr();
          if (matchChar(':') && cVal == swVal && targetPos < 0) targetPos = pos;
          scan = pos;
          pos = savedP;
          continue;
        }
        if (strncmp(&src[scan], "default", 7) == 0 && !isalnum(src[scan + 7]) && src[scan + 7] != '_') {
          int savedP = pos;
          pos = scan + 7;
          if (matchChar(':')) defaultPos = pos;
          scan = pos;
          pos = savedP;
          continue;
        }
      }
      scan++;
    }

    int runFrom = (targetPos >= 0) ? targetPos : defaultPos;
    if (runFrom >= 0) {
      pos = runFrom;
      while (pos < endSwitch - 1 && !breakFlag && !returning && !hasError && !loopBreak) {
        skipWS();
        if (pos >= endSwitch - 1) break;
        if (match("case")) { evalExpr(); expectChar(':', "Expected ':' after case"); continue; }
        if (match("default")) { expectChar(':', "Expected ':' after default"); continue; }
        execStatement();
        yield();
      }
      loopBreak = false;
    }
    pos = endSwitch;
  }

  void execStatement() {
    if (breakFlag || returning || hasError || loopBreak || loopContinue) return;
    skipWS();
    if (pos >= len) return;
    currentLine = lineAtOffset(pos);
    debugCheckpoint(currentLine);
    if (breakFlag) return;

    if (matchChar(';')) return;

    if (match("case")) {
      evalExpr();
      expectChar(':', "Expected ':' after case");
      return;
    }
    if (match("default")) {
      expectChar(':', "Expected ':' after default");
      return;
    }

    if (matchChar('{')) {
      int endB = findMatchingBrace(pos);
      int savedScope = currentScope++;
      execBlock(endB - 1);
      popScope(savedScope);
      currentScope = savedScope;
      pos = endB;
      return;
    }

    if (parseDeclarationList()) return;

    if (match("delete")) {
      matchChar('[');
      matchChar(']');
      evalExpr();
      expectChar(';', "Statement missing ;");
      return;
    }

    if (match("return")) {
      skipWS();
      if (src[pos] != ';') returnVal = evalExpr();
      expectChar(';', "Statement missing ;");
      returning = true;
      return;
    }

    if (match("break")) {
      expectChar(';', "Statement missing ;");
      if (!dryRun) loopBreak = true;
      return;
    }

    if (match("continue")) {
      expectChar(';', "Statement missing ;");
      if (!dryRun) loopContinue = true;
      return;
    }

    if (match("switch")) { handleSwitch(); return; }

    if (match("do")) {
      int bodyPos = pos;
      if (dryRun) {
        execStatement();
        if (!match("while")) { fail("Expected 'while' after 'do'"); return; }
        expectChar('(', "do-while missing '('");
        evalExpr();
        expectChar(')', "do-while missing ')'");
        expectChar(';', "do-while missing ';'");
        return;
      }
      while (!breakFlag && !returning && !loopBreak) {
        pos = bodyPos;
        loopContinue = false;
        execStatement();
        yield();
        if (breakFlag || returning || loopBreak) break;
        loopContinue = false;
        if (!match("while")) { fail("Expected 'while' after 'do'"); return; }
        expectChar('(', "do-while missing '('");
        long cond = evalExpr();
        expectChar(')', "do-while missing ')'");
        expectChar(';', "do-while missing ';'");
        if (!cond) break;
      }
      if (loopBreak) {
        loopBreak = false;
        loopContinue = false;
        pos = bodyPos;
        skipStatement();
        if (match("while")) {
          expectChar('(', "do-while missing '('");
          evalExpr();
          expectChar(')', "do-while missing ')'");
          expectChar(';', "do-while missing ';'");
        }
      }
      return;
    }

    if (match("if")) {
      expectChar('(', "if statement missing '('");
      long cond = evalExpr();
      expectChar(')', "if statement missing ')'");
      if (dryRun) {
        execStatement();
        skipWS();
        if (match("else")) execStatement();
      } else if (cond) {
        execStatement();
        skipWS();
        if (match("else")) skipStatement();
      } else {
        skipStatement();
        skipWS();
        if (match("else")) execStatement();
      }
      return;
    }

    if (match("while")) {
      expectChar('(', "while statement missing '('");
      int condPos = pos;
      long cond = evalExpr();
      expectChar(')', "while statement missing ')'");
      if (dryRun) {
        execStatement();
        return;
      }
      int bodyPos = pos;
      while (cond && !breakFlag && !returning && !loopBreak) {
        pos = bodyPos;
        loopContinue = false;
        execStatement();
        yield();
        if (breakFlag || returning || loopBreak) break;
        loopContinue = false;
        pos = condPos;
        cond = evalExpr();
        matchChar(')');
      }
      loopBreak = false;
      loopContinue = false;
      pos = bodyPos;
      skipStatement();
      return;
    }

    if (match("for")) {
      expectChar('(', "for statement missing '('");
      int savedScope = currentScope++;
      if (!matchChar(';')) execStatement();
      int condPos = pos;
      long cond = 1;
      skipWS();
      if (src[pos] != ';') cond = evalExpr();
      expectChar(';', "for statement missing ';'");
      int iterPos = pos;
      skipWS();
      if (src[pos] != ')') evalAssignmentOrExpr();
      expectChar(')', "for statement missing ')'");
      if (dryRun) {
        execStatement();
        popScope(savedScope);
        currentScope = savedScope;
        return;
      }
      int bodyPos = pos;
      while (cond && !breakFlag && !returning && !loopBreak) {
        pos = bodyPos;
        loopContinue = false;
        execStatement();
        yield();
        if (breakFlag || returning || loopBreak) break;
        loopContinue = false;
        pos = iterPos;
        skipWS();
        if (src[pos] != ')') evalAssignmentOrExpr();
        pos = condPos;
        skipWS();
        cond = (src[pos] != ';') ? evalExpr() : 1;
      }
      loopBreak = false;
      loopContinue = false;
      pos = bodyPos;
      skipStatement();
      popScope(savedScope);
      currentScope = savedScope;
      return;
    }

    if (match("printf")) { handlePrintf(); return; }
    if (match("cout")) { handleCout(); return; }
    if (match("scanf")) { handleScanf(); return; }

    if (match("clrscr")) {
      expectChar('(', "clrscr missing '('");
      expectChar(')', "clrscr missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("CLS");
      return;
    }

    if (match("textcolor")) {
      expectChar('(', "textcolor missing '('");
      long c = evalExpr();
      expectChar(')', "textcolor missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("TXTCOLOR:" + String(c));
      return;
    }

    if (match("delay")) {
      expectChar('(', "delay missing '('");
      long ms = evalExpr();
      expectChar(')', "delay missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) {
        unsigned long t0 = millis();
        while (millis() - t0 < (unsigned long)ms && !breakFlag) delay(5);
      }
      return;
    }

    if (match("sound")) {
      expectChar('(', "sound missing '('");
      long freq = evalExpr();
      expectChar(')', "sound missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("SOUND:" + String(freq));
      return;
    }

    if (match("nosound")) {
      expectChar('(', "nosound missing '('");
      expectChar(')', "nosound missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("NOSOUND");
      return;
    }

    if (match("fpga_poke")) {
      expectChar('(', "fpga_poke missing '('");
      uint8_t addr = (uint8_t)evalExpr();
      expectChar(',', "fpga_poke missing ','");
      uint8_t val = (uint8_t)evalExpr();
      expectChar(')', "fpga_poke missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) {
        addr &= 0x0F;
        fpgaRegs[addr] = val;
        fpgaXferReg(addr, val, true);
      }
      return;
    }

    if (match("outportb")) {
      expectChar('(', "outportb missing '('");
      int pin = (int)evalExpr();
      expectChar(',', "outportb missing ','");
      int val = (int)evalExpr();
      expectChar(')', "outportb missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, val ? HIGH : LOW);
      }
      return;
    }

    // --- BGI <graphics.h> Functions ---
    if (match("initgraph")) {
      expectChar('(', "initgraph missing '('");
      while (pos < len && src[pos] != ')') {
        if (src[pos] == '"') {
          pos++;
          while (pos < len && src[pos] != '"') {
            if (src[pos] == '\\') pos++;
            pos++;
          }
        }
        pos++;
      }
      expectChar(')', "initgraph missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_INIT");
      return;
    }

    if (match("closegraph")) {
      expectChar('(', "closegraph missing '('");
      expectChar(')', "closegraph missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_CLOSE");
      return;
    }

    if (match("cleardevice")) {
      expectChar('(', "cleardevice missing '('");
      expectChar(')', "cleardevice missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_CLEAR");
      return;
    }

    if (match("setcolor")) {
      expectChar('(', "setcolor missing '('");
      long c = evalExpr();
      expectChar(')', "setcolor missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_COLOR:" + String(c));
      return;
    }

    if (match("setfillstyle")) {
      expectChar('(', "setfillstyle missing '('");
      long pat = evalExpr();
      expectChar(',', "setfillstyle missing ','");
      long col = evalExpr();
      expectChar(')', "setfillstyle missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_FILL:" + String(pat) + "," + String(col));
      return;
    }

    if (match("line")) {
      expectChar('(', "line missing '('");
      long x1 = evalExpr(); expectChar(',', "line missing ','");
      long y1 = evalExpr(); expectChar(',', "line missing ','");
      long x2 = evalExpr(); expectChar(',', "line missing ','");
      long y2 = evalExpr();
      expectChar(')', "line missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_LINE:" + String(x1) + "," + String(y1) + "," + String(x2) + "," + String(y2));
      return;
    }

    if (match("rectangle")) {
      expectChar('(', "rectangle missing '('");
      long x1 = evalExpr(); expectChar(',', "rectangle missing ','");
      long y1 = evalExpr(); expectChar(',', "rectangle missing ','");
      long x2 = evalExpr(); expectChar(',', "rectangle missing ','");
      long y2 = evalExpr();
      expectChar(')', "rectangle missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_RECT:" + String(x1) + "," + String(y1) + "," + String(x2) + "," + String(y2));
      return;
    }

    if (match("bar")) {
      expectChar('(', "bar missing '('");
      long x1 = evalExpr(); expectChar(',', "bar missing ','");
      long y1 = evalExpr(); expectChar(',', "bar missing ','");
      long x2 = evalExpr(); expectChar(',', "bar missing ','");
      long y2 = evalExpr();
      expectChar(')', "bar missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_BAR:" + String(x1) + "," + String(y1) + "," + String(x2) + "," + String(y2));
      return;
    }

    if (match("putpixel")) {
      expectChar('(', "putpixel missing '('");
      int x = evalExpr(); expectChar(',', "putpixel missing ','");
      int y = evalExpr(); expectChar(',', "putpixel missing color");
      int col = evalExpr(); expectChar(')', "putpixel missing ')'"); expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_PIXEL:" + String(x) + "," + String(y) + "," + String(col));
      return;
    }

    if (match("ellipse")) {
      expectChar('(', "ellipse missing '('");
      int x = evalExpr(); expectChar(',', "ellipse missing ','");
      int y = evalExpr(); expectChar(',', "ellipse missing start angle");
      int startAngle = evalExpr(); expectChar(',', "ellipse missing end angle");
      int endAngle = evalExpr(); expectChar(',', "ellipse missing x radius");
      int rx = evalExpr(); expectChar(',', "ellipse missing y radius");
      int ry = evalExpr(); expectChar(')', "ellipse missing ')'"); expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_ELLIPSE:" + String(x) + "," + String(y) + "," + String(startAngle) + "," + String(endAngle) + "," + String(rx) + "," + String(ry));
      return;
    }

    if (match("circle")) {
      expectChar('(', "circle missing '('");
      long x = evalExpr(); expectChar(',', "circle missing ','");
      long y = evalExpr(); expectChar(',', "circle missing ','");
      long r = evalExpr();
      expectChar(')', "circle missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_CIRCLE:" + String(x) + "," + String(y) + "," + String(r));
      return;
    }

    if (match("outtextxy")) {
      expectChar('(', "outtextxy missing '('");
      long x = evalExpr(); expectChar(',', "outtextxy missing ','");
      long y = evalExpr(); expectChar(',', "outtextxy missing ','");
      String txt = parseStringLiteral();
      expectChar(')', "outtextxy missing ')'");
      expectChar(';', "Statement missing ;");
      if (!dryRun) dosCmd("BGI_TEXT:" + String(x) + "," + String(y) + "," + txt);
      return;
    }

    evalAssignmentOrExpr();
    expectChar(';', "Statement missing ;");
  }

  void evalAssignmentOrExpr() {
    skipWS();
    int save = pos;

    if (src[pos] == '*' && src[pos + 1] != '=') {
      pos++;
      long addr = evalPrimary();
      String op = parseAssignOp();
      if (op.length() > 0) {
        long rhs = evalExpr();
        if (!dryRun) {
          long cur = vmemRead(addr);
          applyCompoundOp(op, cur, rhs);
          vmemWrite(addr, cur);
        }
        return;
      }
      pos = save;
      evalExpr();
      return;
    }

    String id = parseIdent();
    if (id.length() > 0) {
      if (matchChar('[')) {
        long idx = evalExpr();
        expectChar(']', "Missing ']'");
        String op = parseAssignOp();
        if (op.length() > 0) {
          CArray* arr = getArray(id);
          if (!arr) { fail("Undefined symbol '" + id + "'"); return; }
          long rhs = evalExpr();
          if (!dryRun && idx >= 0 && idx < arr->size) {
            int slot = arr->baseSlot + (int)idx * arr->stride;
            applyCompoundOp(op, vmem[slot], rhs);
          }
          return;
        }
      } else {
        skipWS();
        if (src[pos] == '.' || (src[pos] == '-' && src[pos + 1] == '>')) {
          bool isArrow = (src[pos] == '-');
          pos += isArrow ? 2 : 1;
          String member = parseIdent();
          String op = parseAssignOp();
          if (op.length() > 0) {
            int vidx = findVarIndex(id);
            if (vidx < 0) { fail("Undefined symbol '" + id + "'"); return; }
            int tIdx = isArrow ? vars[vidx].pointeeType : vars[vidx].typeIdx;
            long baseAddr = vars[vidx].val;
            int off = findFieldOffset(tIdx, member);
            if (off < 0) { fail("Unknown field '" + member + "'"); return; }
            long rhs = evalExpr();
            if (!dryRun && isVPtr(baseAddr)) {
              int slot = vptrToSlot(baseAddr) + off;
              applyCompoundOp(op, vmem[slot], rhs);
            }
            return;
          }
        }

        String op = parseAssignOp();
        if (op.length() > 0) {
          if (!varExists(id)) { fail("Undefined symbol '" + id + "'"); return; }
          long rhs = evalExpr();
          if (!dryRun) {
            long cur = getVar(id);
            applyCompoundOp(op, cur, rhs);
            setVar(id, cur);
          }
          return;
        }
      }
    }
    pos = save;
    evalExpr();
  }

  void skipStatement() {
    skipWS();
    if (matchChar('{')) {
      pos = findMatchingBrace(pos);
      return;
    }
    while (pos < len && src[pos] != ';') {
      if (src[pos] == '"') {
        pos++;
        while (pos < len && src[pos] != '"') { if (src[pos] == '\\') pos++; pos++; }
      }
      pos++;
    }
    if (src[pos] == ';') pos++;
  }

  void execBlock(int endPos) {
    while (pos < endPos && !breakFlag && !returning && !hasError && !loopBreak && !loopContinue) {
      skipWS();
      if (pos >= endPos) break;
      execStatement();
      yield();
    }
  }

  int lineAtOffset(int targetPos) {
    int ln = 1;
    for (int i = 0; i < targetPos && i < len; i++) {
      if (src[i] == '\n') ln++;
    }
    return ln;
  }

  int parseTopLevelDeclarations(bool isDryRun) {
    pos = 0;
    currentLine = 1;
    funcCount = 0;
    typeCount = 0;
    varCount = 0;
    arrayCount = 0;
    resetArena();
    currentScope = 0;
    currentThisAddr = -1;
    currentThisType = -1;
    dryRun = isDryRun;

    while (pos < len) {
      skipWS();
      if (pos >= len) break;
      int declLine = currentLine;

      if (match("enum")) {
        parseEnumDef();
        if (hasError) return compileErrLine;
        continue;
      }
      if (match("struct")) {
        parseStructOrClassDef(false);
        if (hasError) return compileErrLine;
        continue;
      }
      if (match("class")) {
        parseStructOrClassDef(true);
        if (hasError) return compileErrLine;
        continue;
      }

      int saveTop = pos;
      bool retVoid = match("void");
      int dummyType = -1;
      bool dummyPtr = false, dummyConst = false;
      bool hasType = retVoid || tryParseTypePrefix(dummyType, dummyPtr, dummyConst);
      if (hasType) {
        while (matchChar('*')) {}
        String ident = parseIdent();
        if (ident.length() > 0 && matchChar('(')) {
          if (funcCount >= MAX_FUNCS) { fail("Too many functions", declLine); return declLine; }
          CFunc& fn = funcs[funcCount];
          fn.name = ident;
          fn.paramCount = 0;
          skipWS();
          if (!matchChar(')')) {
            do {
              int pt = -1;
              bool pptr = false, pconst = false;
              if (!match("void") && !tryParseTypePrefix(pt, pptr, pconst)) {
                fail("Parameter type missing in '" + ident + "'", currentLine);
                return currentLine;
              }
              while (matchChar('*')) pptr = true;
              String p = parseIdent();
              if (p.length() > 0 && fn.paramCount < 6) {
                fn.params[fn.paramCount] = p;
                fn.paramIsPtr[fn.paramCount] = pptr;
                fn.paramCount++;
              }
            } while (matchChar(','));
            if (!matchChar(')')) { fail("Missing ')' in function header", currentLine); return currentLine; }
          }
          if (matchChar('{')) {
            fn.bodyStart = pos;
            int endB = findMatchingBrace(pos);
            fn.bodyEnd = endB - 1;
            pos = endB;
            currentLine = lineAtOffset(pos);
            funcCount++;
            continue;
          } else {
            fail("Expected '{' after function header", currentLine);
            return currentLine;
          }
        }
      }

      pos = saveTop;
      if (parseDeclarationList()) {
        if (hasError) return compileErrLine;
        continue;
      }

      String bad = parseIdent();
      fail((bad.length() > 0) ? ("Declaration syntax error near '" + bad + "'") : "Unexpected character at file scope", declLine);
      return declLine;
    }
    return 0;
  }

public:
  bool compile(const String& code, String& outMsg, int& errLine) {
    src = code.c_str();
    len = code.length();
    hasError = false;
    loopBreak = false;
    loopContinue = false;
    compileErrMsg = "";
    compileErrLine = 0;

    int braceDepth = 0, parenDepth = 0, bracketDepth = 0;
    bool inStr = false;
    int lineTrack = 1;
    for (int i = 0; i < len; i++) {
      char c = src[i];
      if (c == '\n') {
        if (inStr) { errLine = lineTrack; outMsg = "Unterminated string constant"; return false; }
        lineTrack++;
        continue;
      }
      if (inStr) {
        if (c == '\\' && i + 1 < len && src[i + 1] != '\n') { i++; continue; }
        if (c == '"') inStr = false;
        continue;
      }
      if (c == '"') { inStr = true; continue; }
      if (c == '/' && i + 1 < len && src[i + 1] == '/') {
        while (i + 1 < len && src[i + 1] != '\n') i++;
        continue;
      }
      if (c == '{') braceDepth++;
      else if (c == '}') {
        braceDepth--;
        if (braceDepth < 0) { errLine = lineTrack; outMsg = "Unexpected '}'"; return false; }
      } else if (c == '(') parenDepth++;
      else if (c == ')') {
        parenDepth--;
        if (parenDepth < 0) { errLine = lineTrack; outMsg = "Unexpected ')'"; return false; }
      } else if (c == '[') bracketDepth++;
      else if (c == ']') {
        bracketDepth--;
        if (bracketDepth < 0) { errLine = lineTrack; outMsg = "Unexpected ']'"; return false; }
      }
    }
    if (inStr) { errLine = lineTrack; outMsg = "Unterminated string constant"; return false; }
    if (braceDepth != 0) { errLine = lineTrack; outMsg = "Compound statement missing '}'"; return false; }
    if (parenDepth != 0) { errLine = lineTrack; outMsg = "Function call missing ')'"; return false; }
    if (bracketDepth != 0) { errLine = lineTrack; outMsg = "Array subscript missing ']'"; return false; }

    int topErr = parseTopLevelDeclarations(true);
    if (hasError || topErr > 0) {
      dryRun = false;
      errLine = compileErrLine;
      outMsg = compileErrMsg;
      return false;
    }

    bool hasMain = false;
    for (int i = 0; i < funcCount; i++) {
      if (funcs[i].name == "main") hasMain = true;
    }
    if (!hasMain) { errLine = lineTrack; outMsg = "Undefined symbol _main"; return false; }

    int globalVarCount = varCount;
    int globalArrayCount = arrayCount;

    dryRun = true;
    for (int i = 0; i < funcCount; i++) {
      varCount = globalVarCount;
      arrayCount = globalArrayCount;
      currentThisAddr = -1;
      currentThisType = -1;
      currentScope = 1;
      returning = false;
      for (int p = 0; p < funcs[i].paramCount; p++) {
        setVar(funcs[i].params[p], 0, true, -1, funcs[i].paramIsPtr[p], -1, false);
      }
      pos = funcs[i].bodyStart;
      currentLine = lineAtOffset(pos);
      execBlock(funcs[i].bodyEnd);
      if (hasError) {
        dryRun = false;
        errLine = compileErrLine;
        outMsg = compileErrMsg;
        return false;
      }
    }
    dryRun = false;
    outMsg = "Success";
    return true;
  }

  void run(const String& code) {
    String msg; int err;
    if (!compile(code, msg, err)) {
      dosPrint("\nCompile Error (Line " + String(err) + "): " + msg + "\n");
      return;
    }
    hasError = false;
    returning = false;
    loopBreak = false;
    loopContinue = false;
    debugCallDepth = 0;

    parseTopLevelDeclarations(false);
    if (hasError) {
      dosPrint("\nRuntime Error (Line " + String(compileErrLine) + "): " + compileErrMsg + "\n");
      return;
    }

    for (int i = 0; i < funcCount; i++) {
      if (funcs[i].name == "main") {
        pos = funcs[i].bodyStart;
        currentLine = lineAtOffset(pos);
        debugCallStack[debugCallDepth++] = "main";
        if (debugMode) debugStepRequested = true;
        execBlock(funcs[i].bodyEnd);
        debugCallDepth = 0;
        break;
      }
    }
    debugMode = false;
    debugPaused = false;
  }
};

MiniCInterpreter cEngine;

// Classic Turbo C++ SVG Favicon
const char tc_favicon_svg[] PROGMEM = R"rawliteral(<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32"><rect width="32" height="32" rx="4" fill="#0000aa"/><rect x="3" y="3" width="26" height="26" fill="none" stroke="#55ffff" stroke-width="2"/><rect x="5" y="5" width="22" height="6" fill="#c0c0c0"/><text x="16" y="23" text-anchor="middle" fill="#ffff55" font-family="Courier New, monospace" font-weight="900" font-size="14">TC</text></svg>)rawliteral";

// --- Turbo C++ 3.0 Full 90s CRT Monitor Edition ---
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
  <title>Turbo C++ 3.0 // PICORV32 CRT</title>
  <link rel="icon" type="image/svg+xml" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32'%3E%3Crect width='32' height='32' rx='4' fill='%230000aa'/%3E%3Crect x='3' y='3' width='26' height='26' fill='none' stroke='%2355ffff' stroke-width='2'/%3E%3Crect x='5' y='5' width='22' height='6' fill='%23c0c0c0'/%3E%3Ctext x='16' y='23' text-anchor='middle' fill='%23ffff55' font-family='Courier New, monospace' font-weight='900' font-size='14'%3ETC%3C/text%3E%3C/svg%3E">
  <style>
    :root {
      --dos-font: 'Courier New', Courier, monospace;
      --code-size: clamp(22px, 2.8vw, 30px);
      --menu-size: clamp(18px, 2.2vw, 24px);
      --footer-size: clamp(17px, 2.1vw, 23px);
      --ui-size: clamp(16px, 2.0vw, 21px);
    }

    * { box-sizing: border-box; user-select: none; }
    body {
      margin: 0; height: 100dvh; background: #0a0a0a;
      font-family: var(--dos-font);
      font-weight: 900;
      display: flex; flex-direction: column; overflow: hidden;
    }

    @keyframes crtPowerOn {
      0% { transform: scaleY(0.01) scaleX(0.2); filter: brightness(3); }
      45% { transform: scaleY(0.02) scaleX(1.0); filter: brightness(2.2); }
      100% { transform: scaleY(1) scaleX(1); filter: brightness(1); }
    }

    @keyframes dosCaretBlink {
      0%, 49% { opacity: 1; }
      50%, 100% { opacity: 0; }
    }

    #crt-tube {
      flex: 1; display: flex; flex-direction: column; overflow: hidden;
      background: #0000aa;
      border-radius: 16px;
      border: 4px solid #222222;
      box-shadow: inset 0 0 28px rgba(0, 0, 0, 0.72), 0 0 18px rgba(0, 0, 0, 0.9);
      animation: crtPowerOn 0.36s ease-out;
      position: relative;
    }

    /* Curved CRT glass sheen */
    body.crt-mode #crt-tube::before {
      content: ""; position: fixed; inset: 0; pointer-events: none; z-index: 998;
      border-radius: 16px;
      background: linear-gradient(135deg, rgba(255, 255, 255, 0.045) 0%, rgba(255, 255, 255, 0) 42%);
    }

    /* Subtle horizontal CRT scanlines + soft tube vignette */
    body.crt-mode::after {
      content: ""; position: fixed; inset: 0; pointer-events: none; z-index: 999;
      background:
        repeating-linear-gradient(
          to bottom,
          rgba(0, 0, 0, 0.12) 0px,
          rgba(0, 0, 0, 0.12) 1px,
          rgba(255, 255, 255, 0.015) 2px,
          rgba(0, 0, 0, 0.0) 4px
        ),
        radial-gradient(
          ellipse at center,
          rgba(0, 0, 0, 0) 64%,
          rgba(0, 0, 0, 0.24) 88%,
          rgba(0, 0, 0, 0.62) 100%
        );
      box-shadow: inset 0 0 36px rgba(0, 0, 0, 0.55);
    }

    #dos-boot {
      position: fixed; inset: 0; background: #000; color: #ffffff;
      padding: 18px; font-size: var(--code-size); line-height: 1.24; font-weight: 900;
      z-index: 500; white-space: pre-wrap;
    }

    /* Big, bold classic DOS top menu bar */
    #menubar {
      background: #c0c0c0; color: #000; min-height: 40px;
      border-top: 2px solid #ffffff;
      border-bottom: 3px solid #ffffff;
      display: flex; align-items: center; padding: 3px 10px;
      font-size: var(--menu-size); font-weight: 900; gap: 12px;
      flex-shrink: 0; overflow-x: auto;
    }
    .menu-item {
      cursor: pointer; padding: 4px 10px; position: relative;
      white-space: nowrap; font-weight: 900; letter-spacing: 0.3px;
    }
    .menu-item:hover, .menu-item.active {
      background: #000080; color: #ffffff;
      box-shadow: 3px 3px 0 #000000;
    }
    .hk { color: #aa0000; font-weight: 900; }
    .menu-item:hover .hk, .menu-item.active .hk { color: #ffff55; }

    .dropdown {
      display: none; position: fixed; top: 44px; left: 12px;
      background: #c0c0c0; color: #000; border: 3px solid #ffffff;
      box-shadow: 8px 8px 0 #000000; min-width: 320px; max-width: 94vw; z-index: 50;
      padding: 5px 0;
    }
    .menu-item.active .dropdown { display: block; }
    .dd-row {
      padding: 7px 14px; display: flex; justify-content: space-between;
      font-size: var(--menu-size); font-weight: 900; cursor: pointer;
    }
    .dd-row:hover { background: #000080; color: #fff; }
    .dd-sep { border-top: 2px solid #555; margin: 4px 6px; }

    #desktop {
      flex: 1; background: #0000aa; padding: 5px;
      display: flex; flex-direction: column; position: relative; overflow: hidden;
      gap: 5px;
    }
    #win-frame {
      flex: 1; border: 3px double #55ffff; position: relative;
      display: flex; flex-direction: column; overflow: hidden;
      background: #0000aa;
      box-shadow: 6px 6px 0 #000000;
    }
    #win-title {
      background: #0000aa; color: #ffffff; text-align: center;
      font-size: var(--ui-size); font-weight: 900; padding: 3px 10px;
      border-bottom: 2px solid #55ffff; display: flex; justify-content: space-between;
      align-items: center;
    }
    .win-glyph { color: #55ff55; cursor: pointer; }
    .win-num { color: #ffff55; margin-right: 8px; }

    #file-tabs {
      min-height: 32px; display: flex; align-items: stretch; gap: 3px;
      overflow-x: auto; background: #000080; border-bottom: 2px solid #55ffff;
      scrollbar-width: thin; flex-shrink: 0;
    }
    .file-tab {
      border: 2px solid #55aaaa; border-bottom: 0; background: #0000aa;
      color: #ffffff; padding: 4px 10px; font: 900 16px var(--dos-font);
      white-space: nowrap; cursor: pointer; display: inline-flex; align-items: center; gap: 6px;
    }
    .file-tab.active { background: #0000aa; color: #ffff55; border-color: #ffffff; }
    .file-tab.dirty .tab-name::after { content: ' *'; color: #ffff55; }
    .tab-close {
      color: #ff7777; font-weight: 900; padding: 0 3px; border-radius: 2px;
    }
    .tab-close:hover { background: #aa0000; color: #ffffff; }
    .dd-row .hint { color: #333; font-size: 15px; margin-left: 18px; }
    .dd-row:hover .hint { color: #ffff55; }
    #editor-body {
      flex: 1; display: flex; position: relative; overflow: hidden;
      background: #0000aa;
    }
    #gutter {
      width: 68px; background: #000080; color: #55ffff;
      border-right: 2px solid #00aaaa; padding: 12px 8px;
      text-align: right; font-size: var(--code-size); line-height: 1.24; font-weight: 900;
      overflow: hidden; white-space: pre; flex-shrink: 0; cursor: pointer;
    }
    .g-ln { display: block; }
    .g-ln.bp { background: #aa0000; color: #ffff55; font-weight: 900; }
    body.hide-lines #gutter { display: none; }
    body.zoom-editor #msg-pane { display: none; }

    #editor-wrap {
      flex: 1; position: relative; overflow: hidden; background: #0000aa;
    }
    #highlight-layer, #code-input {
      position: absolute; inset: 0; margin: 0; padding: 12px 14px;
      font-family: var(--dos-font);
      font-size: var(--code-size); line-height: 1.24; font-weight: 900; letter-spacing: 0;
      white-space: pre; overflow: auto; border: none; outline: none;
      tab-size: 4;
    }
    #highlight-layer {
      color: #ffff55; pointer-events: none; z-index: 1;
      text-shadow: 0 0 2px rgba(255, 255, 85, 0.25);
    }
    #code-input {
      background: transparent; color: transparent; caret-color: transparent;
      resize: none; z-index: 2; user-select: text;
    }
    .dos-caret {
      display: inline-block;
      background: #55ff55;
      color: #0000aa;
      animation: dosCaretBlink 0.9s steps(1) infinite;
    }
    .dos-caret.ins-mode {
      background: transparent;
      color: inherit;
      border-bottom: 4px solid #ffffff;
    }

    /* Classic Borland cyan vertical scrollbar strip */
    #dos-vscroll {
      width: 20px; background: #00aaaa; color: #000080;
      border-left: 2px solid #55ffff;
      display: flex; flex-direction: column; justify-content: space-between;
      align-items: center; font-size: 14px; font-weight: 900;
      padding: 2px 0; flex-shrink: 0;
    }
    .vs-thumb {
      width: 100%; text-align: center; background: #000080; color: #55ffff;
      padding: 4px 0;
    }

    .sy-kw { color: #ffffff; font-weight: 900; text-shadow: 0 0 2px rgba(255, 255, 255, 0.3); }
    .sy-pp { color: #55ff55; font-weight: 900; }
    .sy-str { color: #55ffff; font-weight: 900; }
    .sy-num { color: #ff77ff; font-weight: 900; }
    .sy-com { color: #cccccc; font-weight: 900; }
    .err-line {
      background: #aa0000; color: #ffffff !important;
      display: inline-block; width: 100%;
    }

    /* Big, bold window & DOS status footers with classic cyan scroll strip */
    #win-footer {
      background: #000080; color: #ffff55; font-size: var(--footer-size); font-weight: 900;
      padding: 4px 12px; border-top: 2px solid #55ffff;
      display: flex; justify-content: space-between; align-items: center; gap: 10px;
    }
    .wf-left { display: flex; align-items: center; gap: 10px; }
    .ins-badge {
      background: #00aaaa; color: #000000; padding: 1px 6px;
      cursor: pointer; border: 1px solid #ffffff;
    }
    .hscroll-bar {
      flex: 1; background: #00aaaa; color: #000080; text-align: center;
      font-size: 14px; letter-spacing: 1px; padding: 1px 6px;
      overflow: hidden; white-space: nowrap;
    }

    #msg-pane {
      height: 94px; background: #00aaaa; color: #000000;
      border: 3px double #ffffff; display: flex; flex-direction: column;
      box-shadow: 6px 6px 0 #000000;
    }
    #msg-title {
      background: #000080; color: #ffffff; text-align: center;
      font-size: var(--ui-size); font-weight: 900; border-bottom: 2px solid #ffffff;
      padding: 2px 8px; display: flex; justify-content: space-between;
    }
    #msg-log {
      flex: 1; padding: 5px 10px; font-size: var(--ui-size); font-weight: 900;
      overflow-y: auto; white-space: pre-wrap; color: #000055;
      background: #00aaaa;
    }
    #statusbar {
      background: #c0c0c0; color: #000; min-height: 40px;
      border-top: 3px solid #ffffff;
      display: flex; align-items: center; padding: 3px 10px;
      font-size: var(--footer-size); font-weight: 900; gap: 12px; overflow-x: auto;
      justify-content: flex-start; flex-shrink: 0;
    }
    .sb-btn {
      cursor: pointer; padding: 3px 8px; white-space: nowrap; font-weight: 900;
    }
    .sb-btn:hover { background: #000080; color: #ffffff; }
    .sb-btn:active { background: #00aa00; color: #fff; }

    .modal-backdrop {
      display: none; position: fixed; inset: 0;
      background: rgba(0,0,0,0.65); z-index: 300;
      justify-content: center; align-items: center;
    }
    .modal-box {
      background: #c0c0c0; color: #000; border: 3px solid #ffffff;
      box-shadow: 12px 12px 0 #000; min-width: 340px; max-width: 92vw;
      padding: 4px;
    }
    .modal-inner { border: 3px double #000; padding: 14px 18px; }
    .modal-title {
      background: #000080; color: #fff; text-align: center;
      font-size: var(--menu-size); font-weight: 900; padding: 4px; margin: -14px -18px 12px -18px;
    }
    .tc-about-card {
      background: #0000aa; color: #ffff55; border: 3px double #ffffff;
      padding: 12px 14px; font-size: 17px; font-weight: 900; line-height: 1.45;
      text-align: center; box-shadow: inset 0 0 0 2px #55ffff;
    }
    .tc-about-hi { color: #ffffff; }
    .tc-about-cy { color: #55ffff; }
    .tc-btn {
      background: #00aa00; color: #fff; border: 2px solid #ffffff;
      padding: 6px 18px; font-family: inherit; font-size: var(--ui-size); font-weight: 900;
      box-shadow: 5px 5px 0 #000; cursor: pointer; margin-top: 10px;
    }
    .tc-btn:active { transform: translate(2px, 2px); box-shadow: 1px 1px 0 #000; }
    #code-input.debug-current { outline: 3px solid #ffff00; }

    #dos-screen {
      display: none; position: fixed; inset: 0; background: #000000;
      color: #ffffff; font-family: var(--dos-font);
      padding: 12px; flex-direction: column; z-index: 200;
    }
    #bgi-wrap {
      display: none; justify-content: center; align-items: center;
      margin-bottom: 8px;
    }
    #bgi-canvas {
      background: #000000;
      border: 3px solid #55ffff;
      box-sizing: content-box;
      width: min(640px, calc(100vw - 36px));
      height: auto;
      max-height: 62dvh;
      aspect-ratio: 2 / 1;
      display: block;
      image-rendering: auto;
      touch-action: none;
      cursor: crosshair;
    }
    #dos-output {
      flex: 1; overflow-y: auto; white-space: pre-wrap;
      font-size: var(--code-size); line-height: 1.24; font-weight: 900;
      user-select: text;
    }
    #dos-input-row {
      display: none; align-items: center; margin-top: 6px;
      border-top: 2px dashed #666; padding-top: 6px;
    }
    #dos-stdin {
      background: transparent; border: none; color: #ffff55;
      font-family: inherit; font-size: var(--code-size); font-weight: 900; outline: none; flex: 1;
    }
    #dos-bar {
      background: #0000aa; color: #ffff55; padding: 6px 10px;
      font-size: var(--footer-size); font-weight: 900; display: flex; justify-content: space-between;
      align-items: center; margin-top: 8px; flex-wrap: wrap; gap: 6px;
      border-top: 2px solid #55ffff;
    }
    .piano-keys { display: flex; gap: 4px; flex-wrap: wrap; }
    .pk-btn {
      background: #c0c0c0; color: #000; border: 2px solid #fff;
      padding: 3px 8px; font-family: inherit; font-weight: 900;
      font-size: 15px; cursor: pointer;
    }
    .pk-btn:active { background: #ffff55; }
  </style>
</head>
<body class="crt-mode">
  <div id="crt-tube">
  <div id="dos-boot"></div>

  <div id="menubar">
    <div class="menu-item" onclick="toggleMenu(this)">&#8801;
      <div class="dropdown">
        <div class="dd-row" onclick="aboutTC()"><span>About Turbo C++...</span></div>
        <div class="dd-sep"></div>
        <div class="dd-row" onclick="loadSample('PTR')"><span>Demo: Pointers, Swap &amp; Array</span></div>
        <div class="dd-row" onclick="loadSample('OOP')"><span>Demo: Class, Ctor &amp; new/ptr</span></div>
        <div class="dd-row" onclick="loadSample('PIANO')"><span>Demo: Mini Piano (BGI+Sound)</span></div>
        <div class="dd-row" onclick="loadSample('BGI')"><span>Demo: EGA/VGA BGI Graphics</span></div>
        <div class="dd-row" onclick="loadSample('FPGA')"><span>Demo: PICORV32 Bus Sweep</span></div>
        <div class="dd-row" onclick="loadSample('EULER')"><span>Demo: Project Euler #1</span></div>
        <div class="dd-row" onclick="loadSample('SOUND')"><span>Demo: PC Speaker Synth</span></div>
        <div class="dd-row" onclick="loadSample('INPUT')"><span>Demo: Interactive scanf()</span></div>
        <div class="dd-sep"></div>
        <div class="dd-row" onclick="showTemplates()"><span>Code Templates...</span><span>Alt+T</span></div>
        <div class="dd-row" onclick="showGraphicsGallery()"><span>Graphics Demo Gallery...</span></div>
      </div>
    </div>
    <div class="menu-item" onclick="toggleMenu(this)"><span class="hk">F</span>ile
      <div class="dropdown">
        <div class="dd-row" onclick="newFile()"><span>New</span><span>Alt+N</span></div>
        <div class="dd-row" onclick="openFileModal()"><span>Open...</span><span>Alt+O</span></div>
        <div class="dd-row" onclick="saveFilePrompt()"><span>Save</span><span>Alt+S</span></div>
        <div class="dd-row" onclick="saveAllFiles()"><span>Save All Files</span><span>Ctrl+S</span></div>
        <div class="dd-row" onclick="closeTabByName(activeFile)"><span>Close Tab</span></div>
        <div class="dd-sep"></div>
        <div class="dd-row" onclick="exportActiveFile()"><span>Export Active Source...</span></div>
        <div class="dd-row" onclick="exportHostCppAndScript()"><span>Export Host C++ + Build Script</span></div>
        <div class="dd-row" onclick="toggleFullscreen()"><span>Fullscreen</span><span>Alt+F</span></div>
      </div>
    </div>
    <div class="menu-item" onclick="toggleMenu(this)"><span class="hk">P</span>roject
      <div class="dropdown">
        <div class="dd-row" onclick="newProject()"><span>New Project...</span></div>
        <div class="dd-row" onclick="deleteProjectPrompt()"><span>Delete Project...</span></div>
        <div class="dd-row" onclick="projectManager()"><span>Project Manager...</span><span>Alt+P</span></div>
        <div class="dd-row" onclick="exportProjectBundle()"><span>Export Project Bundle (.JSON)</span></div>
        <div class="dd-row" onclick="saveAllFiles()"><span>Save All Files</span><span>Ctrl+S</span></div>
      </div>
    </div>
    <div class="menu-item" onclick="toggleMenu(this)"><span class="hk">H</span>elp
      <div class="dropdown">
        <div class="dd-row" onclick="showHelp('overview')"><span>IDE Help</span><span>Alt+H</span></div>
        <div class="dd-row" onclick="showHelp('language')"><span>C/C++ Language Reference</span></div>
        <div class="dd-row" onclick="showHelp('libraries')"><span>Library Reference</span></div>
        <div class="dd-row" onclick="showHelp('picorv32')"><span>PICORV32 API</span></div>
        <div class="dd-row" onclick="showHelp('limits')"><span>Interpreter Notes</span></div>
      </div>
    </div>
    <div class="menu-item" onclick="toggleMenu(this)"><span class="hk">R</span>un
      <div class="dropdown">
        <div class="dd-row" onclick="runCode()"><span>Run</span><span>Alt+R</span></div>
        <div class="dd-row" onclick="showDosScreen()"><span>User screen</span><span>Alt+U</span></div>
      </div>
    </div>
    <div class="menu-item" onclick="toggleMenu(this)"><span class="hk">C</span>ompile
      <div class="dropdown">
        <div class="dd-row" onclick="compileCode()"><span>Compile</span><span>Alt+C</span></div>
      </div>
    </div>
    <div class="menu-item" onclick="toggleMenu(this)"><span class="hk">D</span>ebug
      <div class="dropdown">
        <div class="dd-row" onclick="debugRun()"><span>Start Debugging</span></div>
        <div class="dd-row" onclick="toggleBreakpoint()"><span>Toggle Breakpoint</span><span>Alt+B</span></div>
        <div class="dd-row" onclick="debugStep()"><span>Step</span><span>Alt+I</span></div>
        <div class="dd-row" onclick="debugContinue()"><span>Continue</span><span>Alt+E</span></div>
        <div class="dd-sep"></div>
        <div class="dd-row" onclick="inspectFpga()"><span>Inspect Regs</span><span>Alt+G</span></div>
        <div class="dd-row" onclick="toggleLines()"><span>Toggle Line Numbers</span><span>Alt+L</span></div>
        <div class="dd-row" onclick="toggleCrt()"><span>Toggle VGA Scanlines</span><span>Alt+V</span></div>
        <div class="dd-row" onclick="toggleZoom()"><span>Zoom Editor</span><span>Alt+Z</span></div>
      </div>
    </div>
  </div>

  <div id="desktop" onclick="closeMenus()">
    <div id="win-frame">
      <div id="win-title">
        <span class="win-glyph" title="Close Active Tab" onclick="closeTabByName(activeFile)">&#9556;&#9552;[&#9632;]&#9552;</span>
        <span id="fname-label">NONAME00.CPP</span>
        <span><span class="win-num" id="win-num">1</span><span class="win-glyph" title="Zoom Editor (Alt+Z)" onclick="toggleZoom()">&#9552;[&#8597;]&#9559;</span></span>
      </div>
      <div id="file-tabs" aria-label="Open source files"></div>
      <div id="editor-body">
        <div id="gutter" title="Click line number to toggle breakpoint">1</div>
        <div id="editor-wrap">
          <pre id="highlight-layer" aria-hidden="true"></pre>
          <textarea id="code-input" spellcheck="false" autocomplete="off" autocapitalize="off"></textarea>
        </div>
        <div id="dos-vscroll" aria-hidden="true">
          <span>&#9650;</span>
          <span class="vs-thumb">&#9608;</span>
          <span>&#9660;</span>
        </div>
      </div>
      <div id="win-footer">
        <span class="wf-left">
          <span id="cursor-pos">1:1</span>
          <span class="ins-badge" id="ins-badge" title="Toggle Insert/Overwrite (Ins)" onclick="toggleOverwrite()">INS</span>
        </span>
        <span class="hscroll-bar">&#9668; &#9617;&#9617;&#9617; TURBO C++ // PICORV32 &#9617;&#9617;&#9617; &#9658;</span>
        <span id="ws-stat">LINK: UP</span>
      </div>
    </div>

    <div id="msg-pane">
      <div id="msg-title">
        <span>&#9556;&#9552;[&#9632;]</span>
        <span>Message</span>
        <span>[&#8595;]&#9552;&#9559;</span>
      </div>
      <div id="msg-log">Borland Turbo C++ Version 3.0  Copyright (c) 1992 Borland International&#10;PICORV32 Ready.</div>
    </div>

    <div id="modal" class="modal-backdrop">
      <div class="modal-box">
        <div class="modal-inner">
          <div class="modal-title" id="modal-title">Compiling</div>
          <div id="modal-body" style="font-size:18px; font-weight:900; line-height:1.4; white-space:pre-wrap;"></div>
          <div style="text-align:center;">
            <button class="tc-btn" id="modal-ok" onclick="closeModal()">OK</button>
          </div>
        </div>
      </div>
    </div>
  </div>

  <div id="statusbar">
    <span class="sb-btn" onclick="showHelp('overview')"><span class="hk">Alt+H</span> Help</span>
    <span class="sb-btn" onclick="openFileModal()"><span class="hk">Alt+O</span> Open</span>
    <span class="sb-btn" onclick="saveFilePrompt()"><span class="hk">Alt+S</span> Save</span>
    <span class="sb-btn" onclick="compileCode()"><span class="hk">Alt+C</span> Compile</span>
    <span class="sb-btn" onclick="runCode()"><span class="hk">Alt+R</span> Run</span>
    <span class="sb-btn" onclick="toggleFullscreen()"><span class="hk">Alt+F</span> Fullscreen</span>
  </div>
  </div>

  <div id="dos-screen">
    <div id="bgi-wrap">
      <canvas id="bgi-canvas" width="640" height="320"></canvas>
    </div>
    <div id="dos-output">C:\TC\BIN&gt;</div>
    <div id="dos-input-row">
      <span style="color:#ffff55;">&gt;&nbsp;</span>
      <input id="dos-stdin" type="text" autocomplete="off">
    </div>
    <div id="dos-bar">
      <div class="piano-keys">
        <span style="color:#55ffff;">KEYS:</span>
        <button class="pk-btn" onclick="sendKeyAscii(97)">A:C4</button>
        <button class="pk-btn" onclick="sendKeyAscii(115)">S:D4</button>
        <button class="pk-btn" onclick="sendKeyAscii(100)">D:E4</button>
        <button class="pk-btn" onclick="sendKeyAscii(102)">F:F4</button>
        <button class="pk-btn" onclick="sendKeyAscii(103)">G:G4</button>
        <button class="pk-btn" onclick="sendKeyAscii(104)">H:A4</button>
        <button class="pk-btn" onclick="sendKeyAscii(106)">J:B4</button>
        <button class="pk-btn" onclick="sendKeyAscii(107)">K:C5</button>
        <button class="pk-btn" onclick="sendKeyAscii(113)">Q:QUIT</button>
      </div>
      <span>
        <button class="tc-btn" style="margin:0; padding:3px 10px; background:#aa0000;" onclick="stopExec()">BREAK</button>
        <button class="tc-btn" style="margin:0; padding:3px 10px;" onclick="hideDosScreen()">IDE (ESC)</button>
      </span>
    </div>
  </div>

  <script>
    const editor = document.getElementById('code-input');
    const hl = document.getElementById('highlight-layer');
    const gutter = document.getElementById('gutter');
    const cursorPos = document.getElementById('cursor-pos');
    const msgLog = document.getElementById('msg-log');
    const dosScreen = document.getElementById('dos-screen');
    const dosOut = document.getElementById('dos-output');
    const dosInRow = document.getElementById('dos-input-row');
    const dosStdin = document.getElementById('dos-stdin');
    const dosBoot = document.getElementById('dos-boot');
    const bgiWrap = document.getElementById('bgi-wrap');
    const bgiCanvas = document.getElementById('bgi-canvas');
    const ctx = bgiCanvas.getContext('2d');

    const BGI_WIDTH = 640;
    const BGI_HEIGHT = 320;
    const resizeBgiCanvas = () => {
      const cssWidth = bgiCanvas.clientWidth;
      const cssHeight = bgiCanvas.clientHeight;
      if (!cssWidth || !cssHeight) return;

      const dpr = Math.min(window.devicePixelRatio || 1, 3);
      const pixelWidth = Math.round(cssWidth * dpr);
      const pixelHeight = Math.round(cssHeight * dpr);

      if (bgiCanvas.width !== pixelWidth || bgiCanvas.height !== pixelHeight) {
        bgiCanvas.width = pixelWidth;
        bgiCanvas.height = pixelHeight;
      }

      ctx.setTransform(
        pixelWidth / BGI_WIDTH, 0,
        0, pixelHeight / BGI_HEIGHT,
        0, 0
      );
    };

    let ws;
    let sfxOn = true;
    let overwriteMode = false;
    let errorLineNum = 0;
    let debugBreakpoints = new Set();
    let debugPausedLine = 0;
    let debugWatchNames = [];
    let lastDebugVars = '';
    let lastDebugStack = '';
    let openFiles = {};
    let dirtyFiles = {};
    let activeFile = 'NONAME00.CPP';
    let currentProject = 'UNTITLED';
    let projectQueue = [];
    let projectManifest = [];

    const sourceExtension = (name) => /\.(CPP|C|H|HPP|PRJ)$/i.test(name);
    const normaliseFileName = (name) => {
      let n = (name || 'NONAME00.CPP').trim().replace(/^\/+/, '').replace(/[^a-zA-Z0-9_.-]/g, '_').toUpperCase();
      if (!/\.(CPP|C|H|HPP|PRJ)$/.test(n)) n += '.CPP';
      return n.slice(0, 28);
    };
    const rememberActiveFile = () => {
      openFiles[activeFile] = editor.value;
    };

    const triggerDownload = (filename, content, mime = 'text/plain;charset=utf-8') => {
      const blob = new Blob([content], { type: mime });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = filename;
      document.body.appendChild(a);
      a.click();
      setTimeout(() => {
        URL.revokeObjectURL(url);
        a.remove();
      }, 250);
    };

    const exportActiveFile = () => {
      closeMenus();
      rememberActiveFile();
      const fn = activeFile || 'NONAME00.CPP';
      triggerDownload(fn, editor.value || '');
      msgLog.textContent = 'Exported ' + fn + ' to host device.';
    };

    const exportProjectBundle = () => {
      closeMenus();
      rememberActiveFile();
      const bundle = {
        project: currentProject || 'UNTITLED',
        exportedAt: new Date().toISOString(),
        target: 'PICORV32',
        files: openFiles
      };
      const outName = (currentProject || 'PROJECT').toLowerCase() + '_bundle.json';
      triggerDownload(outName, JSON.stringify(bundle, null, 2), 'application/json;charset=utf-8');
      msgLog.textContent = 'Exported project bundle ' + outName + ' (' + Object.keys(openFiles).length + ' file(s)).';
    };

    const exportHostCppAndScript = () => {
      closeMenus();
      rememberActiveFile();
      let combined;
      try {
        combined = buildActiveSource();
      } catch (err) {
        combined = editor.value;
      }
      const hostCpp = [
        '/* Exported from Turbo C++ 3.0 IDE (PICORV32) */',
        '#include <cstdio>',
        '#include <cstdlib>',
        '#include <cstring>',
        '#include <iostream>',
        '#include <chrono>',
        '#include <thread>',
        '',
        'static inline void clrscr() { std::cout << "\\033[2J\\033[H"; }',
        'static inline void textcolor(int) {}',
        'static inline void sound(int) {}',
        'static inline void nosound() {}',
        'static inline void delay(int ms) { if (ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }',
        'static inline int kbhit() { return 0; }',
        'static inline int getch() { return std::getchar(); }',
        'static inline int mousex() { return 0; }',
        'static inline int mousey() { return 0; }',
        'static inline int mouseclick() { return 0; }',
        'static inline void fpga_poke(int, int) {}',
        'static inline int fpga_peek(int) { return 0; }',
        'static inline void outportb(int, int) {}',
        'static inline int inportb(int) { return 0; }',
        'static inline void initgraph(int*, int*, const char*) {}',
        'static inline void closegraph() {}',
        'static inline void cleardevice() {}',
        'static inline void setcolor(int) {}',
        'static inline void setfillstyle(int, int) {}',
        'static inline void line(int, int, int, int) {}',
        'static inline void rectangle(int, int, int, int) {}',
        'static inline void bar(int, int, int, int) {}',
        'static inline void putpixel(int, int, int) {}',
        'static inline void ellipse(int, int, int, int, int, int) {}',
        'static inline void circle(int, int, int) {}',
        'static inline void outtextxy(int, int, const char* s) { if (s) std::printf("[BGI] %s\\n", s); }',
        '',
        combined.replace(/\bvoid\s+main\s*\(/g, 'int main(')
      ].join('\n');

      const base = (activeFile || 'PROGRAM.CPP').replace(/\.[^.]+$/, '').toLowerCase();
      const buildSh = [
        '#!/usr/bin/env bash',
        'set -e',
        'g++ -std=c++17 -O2 "' + base + '_host.cpp" -o "' + base + '"',
        'echo "Built native executable: ./' + base + '"',
        '"./' + base + '"'
      ].join('\n');

      const buildBat = [
        '@echo off',
        'g++ -std=c++17 -O2 "' + base + '_host.cpp" -o "' + base + '.exe"',
        'if %errorlevel% equ 0 (',
        '  echo Built native executable: ' + base + '.exe',
        '  "' + base + '.exe"',
        ')'
      ].join('\r\n');

      triggerDownload(base + '_host.cpp', hostCpp);
      setTimeout(() => triggerDownload('build_host.sh', buildSh), 180);
      setTimeout(() => triggerDownload('build_host.bat', buildBat), 360);
      showModal('Exported Host C++ + Build Scripts',
        'Downloaded:\n1. ' + base + '_host.cpp\n2. build_host.sh (Linux/macOS g++ -> binary)\n3. build_host.bat (Windows g++/MinGW -> .exe)\n\nRun the build script on your host PC to compile a true native executable.');
    };

    const renderTabs = () => {
      const bar = document.getElementById('file-tabs');
      bar.innerHTML = '';
      const names = Object.keys(openFiles);
      const winNum = document.getElementById('win-num');
      if (winNum) winNum.textContent = String(Math.max(1, names.indexOf(activeFile) + 1));
      names.forEach(name => {
        const tab = document.createElement('button');
        tab.className = 'file-tab' + (name === activeFile ? ' active' : '') + (dirtyFiles[name] ? ' dirty' : '');
        tab.title = 'Switch to ' + name;
        tab.onclick = () => switchFile(name);

        const labelSpan = document.createElement('span');
        labelSpan.className = 'tab-name';
        labelSpan.textContent = name;
        tab.appendChild(labelSpan);

        const closeSpan = document.createElement('span');
        closeSpan.className = 'tab-close';
        closeSpan.textContent = '×';
        closeSpan.title = 'Close ' + name;
        closeSpan.onclick = (ev) => {
          ev.stopPropagation();
          closeTabByName(name);
        };
        tab.appendChild(closeSpan);

        bar.appendChild(tab);
      });
    };
    const closeTabByName = (name) => {
      closeMenus();
      if (!(name in openFiles)) return;
      if (dirtyFiles[name] && !confirm('Close unsaved file ' + name + '?')) return;
      if (name === activeFile) rememberActiveFile();
      delete openFiles[name];
      delete dirtyFiles[name];
      const remaining = Object.keys(openFiles);
      if (remaining.length === 0) {
        activeFile = 'NONAME00.CPP';
        openFiles[activeFile] = '';
        document.getElementById('fname-label').textContent = activeFile;
        editor.value = '';
      } else if (activeFile === name) {
        activeFile = remaining[0];
        document.getElementById('fname-label').textContent = activeFile;
        editor.value = openFiles[activeFile] || '';
      }
      errorLineNum = 0;
      updateHighlight();
      renderTabs();
      msgLog.textContent = 'Closed tab ' + name + '.';
    };
    const switchFile = (name) => {
      if (!(name in openFiles)) return;
      rememberActiveFile();
      activeFile = name;
      document.getElementById('fname-label').textContent = name;
      editor.value = openFiles[name] || '';
      errorLineNum = 0;
      updateHighlight();
      renderTabs();
      msgLog.textContent = 'Active file: ' + name + (dirtyFiles[name] ? ' (modified)' : '');
    };
    const setActiveFile = (name, content, clean = true) => {
      rememberActiveFile();
      activeFile = normaliseFileName(name);
      openFiles[activeFile] = content || '';
      if (clean) delete dirtyFiles[activeFile]; else dirtyFiles[activeFile] = true;
      document.getElementById('fname-label').textContent = activeFile;
      editor.value = openFiles[activeFile];
      errorLineNum = 0;
      updateHighlight();
      renderTabs();
    };

    const egaPalette = [
      "#000000", "#0000aa", "#00aa00", "#00aaaa",
      "#aa0000", "#aa00aa", "#aa5500", "#aaaaaa",
      "#555555", "#5555ff", "#55ff55", "#55ffff",
      "#ff5555", "#ff55ff", "#ffff55", "#ffffff"
    ];
    let bgiStroke = "#ffffff";
    let bgiFill = "#ffffff";

    const handleBgiCmd = (c) => {
      if (c === 'BGI_INIT') {
        bgiWrap.style.display = 'flex';
        resizeBgiCanvas();
        ctx.fillStyle = '#000000';
        ctx.fillRect(0, 0, BGI_WIDTH, BGI_HEIGHT);
        ctx.font = 'bold 14px Courier New';
        ctx.textBaseline = 'alphabetic';
        return;
      }
      if (c === 'BGI_CLOSE') {
        bgiWrap.style.display = 'none';
        return;
      }
      if (c === 'BGI_CLEAR') {
        ctx.fillStyle = '#000000';
        ctx.fillRect(0, 0, BGI_WIDTH, BGI_HEIGHT);
        return;
      }
      if (c.startsWith('BGI_COLOR:')) {
        const idx = parseInt(c.slice(10)) & 15;
        bgiStroke = egaPalette[idx];
        return;
      }
      if (c.startsWith('BGI_FILL:')) {
        const parts = c.slice(9).split(',');
        const idx = parseInt(parts[1] || '15') & 15;
        bgiFill = egaPalette[idx];
        return;
      }
      if (c.startsWith('BGI_LINE:')) {
        const p = c.slice(9).split(',').map(Number);
        ctx.strokeStyle = bgiStroke;
        ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(p[2], p[3]); ctx.stroke();
        return;
      }
      if (c.startsWith('BGI_RECT:')) {
        const p = c.slice(9).split(',').map(Number);
        ctx.strokeStyle = bgiStroke;
        ctx.lineWidth = 2;
        ctx.strokeRect(p[0], p[1], p[2] - p[0], p[3] - p[1]);
        return;
      }
      if (c.startsWith('BGI_BAR:')) {
        const p = c.slice(8).split(',').map(Number);
        ctx.fillStyle = bgiFill;
        ctx.fillRect(p[0], p[1], p[2] - p[0], p[3] - p[1]);
        return;
      }
      if (c.startsWith('BGI_CIRCLE:')) {
        const p = c.slice(11).split(',').map(Number);
        ctx.strokeStyle = bgiStroke;
        ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(p[0], p[1], p[2], 0, Math.PI * 2); ctx.stroke();
        return;
      }
      if (c.startsWith('BGI_PIXEL:')) {
        const p = c.slice(10).split(',').map(Number);
        ctx.fillStyle = egaPalette[(p[2] || 0) & 15]; ctx.fillRect(p[0], p[1], 2, 2); return;
      }
      if (c.startsWith('BGI_ELLIPSE:')) {
        const p = c.slice(12).split(',').map(Number);
        const start = (p[2] || 0) * Math.PI / 180;
        const end = (p[3] === undefined ? 360 : p[3]) * Math.PI / 180;
        ctx.strokeStyle = bgiStroke; ctx.lineWidth = 2; ctx.beginPath();
        ctx.ellipse(p[0], p[1], Math.max(1, Math.abs(p[4])), Math.max(1, Math.abs(p[5])), 0, start, end); ctx.stroke(); return;
      }
      if (c.startsWith('BGI_TEXT:')) {
        const firstComma = c.indexOf(',');
        const secondComma = c.indexOf(',', firstComma + 1);
        const x = parseInt(c.slice(9, firstComma));
        const y = parseInt(c.slice(firstComma + 1, secondComma));
        const txt = c.slice(secondComma + 1);
        ctx.fillStyle = bgiStroke;
        ctx.fillText(txt, x, y + 12);
      }
    };

    const sendMouseState = (ev, buttons) => {
      const r = bgiCanvas.getBoundingClientRect();
      const x = Math.max(0, Math.min(639, Math.round((ev.clientX - r.left) * BGI_WIDTH / r.width)));
      const y = Math.max(0, Math.min(319, Math.round((ev.clientY - r.top) * BGI_HEIGHT / r.height)));
      if (ws && ws.readyState === WebSocket.OPEN) ws.send(`MOUSE::${x},${y},${buttons}`);
    };
    bgiCanvas.addEventListener('pointerdown', ev => { bgiCanvas.setPointerCapture(ev.pointerId); sendMouseState(ev, ev.buttons || 1); });
    bgiCanvas.addEventListener('pointermove', ev => { if (ev.buttons) sendMouseState(ev, ev.buttons); });
    bgiCanvas.addEventListener('pointerup', ev => sendMouseState(ev, 0));

    const audioCtx = new (window.AudioContext || window.webkitAudioContext)();
    let activeOsc = null;

    const tone = (freq, dur, type = 'square', vol = 0.025) => {
      if (!sfxOn) return;
      if (audioCtx.state === 'suspended') audioCtx.resume();
      const osc = audioCtx.createOscillator();
      const gain = audioCtx.createGain();
      osc.type = type;
      osc.frequency.value = freq;
      gain.gain.setValueAtTime(vol, audioCtx.currentTime);
      gain.gain.exponentialRampToValueAtTime(0.0001, audioCtx.currentTime + dur);
      osc.connect(gain); gain.connect(audioCtx.destination);
      osc.start(); osc.stop(audioCtx.currentTime + dur);
    };

    const floppySeek = () => {
      if (!sfxOn) return;
      [190, 240, 175, 220].forEach((f, idx) => {
        setTimeout(() => tone(f, 0.045, 'sawtooth', 0.03), idx * 55);
      });
    };

    const stopSpeaker = () => {
      if (activeOsc) { try { activeOsc.stop(); } catch(e){} activeOsc = null; }
    };

    const pcSpeaker = (freq) => {
      stopSpeaker();
      if (freq <= 0) return;
      if (audioCtx.state === 'suspended') audioCtx.resume();
      const osc = audioCtx.createOscillator();
      const gain = audioCtx.createGain();
      osc.type = 'square';
      osc.frequency.value = freq;
      gain.gain.value = 0.04;
      osc.connect(gain); gain.connect(audioCtx.destination);
      osc.start();
      activeOsc = osc;
    };

    const bootSeq = [
      "Starting MS-DOS...",
      "HIMEM is testing extended memory...done.",
      "EGAVGA.BGI GRAPHICS DRIVER V3.0 LOADED.",
      "PICORV32 SPI BRIDGE DRIVER V1.0 LOADED.",
      "",
      "C:\\>CD TC\\BIN",
      "C:\\TC\\BIN>TC.EXE"
    ];
    let bootIdx = 0;
    const runDosBoot = () => {
      if (bootIdx < bootSeq.length) {
        dosBoot.textContent += bootSeq[bootIdx++] + "\n";
        setTimeout(runDosBoot, 80);
        return;
      }
      setTimeout(() => { dosBoot.style.display = 'none'; editor.focus(); }, 150);
    };
    setTimeout(() => { dosBoot.style.display = 'none'; }, 1400);
    runDosBoot();

    const samples = {
      PTR: [
        "#include <stdio.h>",
        "",
        "void swapInts(int* a, int* b) {",
        "    int tmp = *a;",
        "    *a = *b;",
        "    *b = tmp;",
        "}",
        "",
        "void main() {",
        "    int x = 15, y = 40;",
        "    int* px = &x;",
        "    int* py = &y;",
        "    printf(\"Before swap: x=%d y=%d\\n\", *px, *py);",
        "    swapInts(px, py);",
        "    printf(\"After swap : x=%d y=%d\\n\", x, y);",
        "",
        "    int nums[4] = {10, 20, 30, 40};",
        "    int* pArr = &nums[0];",
        "    int sum = 0, i;",
        "    for (i = 0; i < 4; i++) {",
        "        sum += *(pArr + i);",
        "    }",
        "    printf(\"Array pointer sum = %d\\n\", sum);",
        "}"
      ].join("\n"),
      OOP: [
        "#include <stdio.h>",
        "",
        "enum State { OFF = 0, ON = 1 };",
        "",
        "class Box {",
        "public:",
        "    int val;",
        "    Box(int v) {",
        "        val = v;",
        "    }",
        "    void add(int n) {",
        "        val += n;",
        "    }",
        "};",
        "",
        "void main() {",
        "    Box b(10);",
        "    Box* pb = new Box(5);",
        "    b.add(pb->val);",
        "    int x = 42;",
        "    int* px = &x;",
        "    *px += 8;",
        "    delete pb;",
        "    printf(\"b.val=%d x=%d\\n\", b.val, x);",
        "}"
      ].join("\n"),
      ANIM: [
        "#include <graphics.h>", "#include <dos.h>", "",
        "void main() {", "    int r, x;", "    int gd = 0, gm = 0;", "    initgraph(&gd, &gm, \"\");", "    for (r = 5; r < 145; r += 5) {", "        cleardevice();", "        setcolor(11);", "        circle(320, 150, r);", "        setcolor(14);", "        outtextxy(210, 285, \"BGI ANIMATION DEMO\");", "        delay(35);", "    }", "    getch();", "    closegraph();", "}"
      ].join("\n"),
      MOUSE: [
        "#include <graphics.h>", "#include <conio.h>", "#include <dos.h>", "",
        "void main() {", "    int gd = 0, gm = 0;", "    initgraph(&gd, &gm, \"\");", "    setcolor(14);", "    outtextxy(18, 12, \"CLICK OR TOUCH TO DRAW - ESC TO EXIT\");", "    while (!kbhit()) {", "        if (mouseclick()) {", "            setcolor(11);", "            circle(mousex(), mousey(), 7);", "        }", "        delay(20);", "    }", "    getch();", "    closegraph();", "}"
      ].join("\n"),
      PIANO: [
        "#include <graphics.h>",
        "#include <conio.h>",
        "#include <dos.h>",
        "",
        "void drawPiano(int activeKey) {",
        "    int i, x;",
        "    for (i = 0; i < 8; i++) {",
        "        x = 60 + i * 65;",
        "        if (i == activeKey) {",
        "            setfillstyle(1, 11);",
        "        } else {",
        "            setfillstyle(1, 15);",
        "        }",
        "        bar(x, 60, x + 58, 240);",
        "        setcolor(1);",
        "        rectangle(x, 60, x + 58, 240);",
        "        if (i != 2 && i != 6 && i != 7) {",
        "            setfillstyle(1, 0);",
        "            bar(x + 42, 60, x + 74, 165);",
        "        }",
        "    }",
        "    setcolor(14);",
        "    outtextxy(60, 20, \"TURBO C++ BGI PIANO - KEYS: A S D F G H J K (Q = EXIT)\");",
        "    outtextxy(60, 260, \"A=C4  S=D4  D=E4  F=F4  G=G4  H=A4  J=B4  K=C5\");",
        "}",
        "",
        "void main() {",
        "    int gd = 0, gm = 0, k, idx;",
        "    int freqs[8] = {262, 294, 330, 349, 392, 440, 494, 523};",
        "    initgraph(&gd, &gm, \"\");",
        "    drawPiano(-1);",
        "    while (1) {",
        "        k = getch();",
        "        if (k == 113 || k == 81) break;",
        "        idx = -1;",
        "        switch (k) {",
        "            case 97:  idx = 0; break;",
        "            case 115: idx = 1; break;",
        "            case 100: idx = 2; break;",
        "            case 102: idx = 3; break;",
        "            case 103: idx = 4; break;",
        "            case 104: idx = 5; break;",
        "            case 106: idx = 6; break;",
        "            case 107: idx = 7; break;",
        "        }",
        "        if (idx >= 0) {",
        "            drawPiano(idx);",
        "            fpga_poke(0, freqs[idx] & 255);",
        "            sound(freqs[idx]);",
        "            delay(220);",
        "            nosound();",
        "            drawPiano(-1);",
        "        }",
        "    }",
        "    closegraph();",
        "}"
      ].join("\n"),
      BGI: [
        "#include <graphics.h>",
        "#include <dos.h>",
        "",
        "void main() {",
        "    int gd = 0, gm = 0, i;",
        "    initgraph(&gd, &gm, \"\");",
        "    setcolor(14);",
        "    outtextxy(175, 16, \"BORLAND GRAPHICS INTERFACE (BGI)\");",
        "    for (i = 1; i <= 12; i++) {",
        "        setcolor(i + 3);",
        "        circle(320, 170, i * 10);",
        "        delay(60);",
        "    }",
        "    for (i = 0; i < 8; i++) {",
        "        setfillstyle(1, i + 1);",
        "        bar(50 + i * 70, 275, 105 + i * 70, 305);",
        "        delay(50);",
        "    }",
        "}"
      ].join("\n"),
      FPGA: [
        "#include <stdio.h>",
        "#include <dos.h>",
        "",
        "void main() {",
        "    int i, val;",
        "    clrscr();",
        "    printf(\"BORLAND TURBO C++ 3.0 // PICORV32\\n\");",
        "    printf(\"==================================\\n\");",
        "    for (i = 0; i < 8; i++) {",
        "        val = (i + 1) * 17;",
        "        fpga_poke(i, val);",
        "        printf(\"REG[0x%02X] -> 0x%02X (%d)\\n\", i, fpga_peek(i), val);",
        "        delay(80);",
        "    }",
        "    printf(\"\\nDone! Press ESC to return to IDE.\");",
        "}"
      ].join("\n"),
      EULER: [
        "#include <iostream.h>",
        "#include <conio.h>",
        "",
        "void main() {",
        "    int c, sum = 0;",
        "    clrscr();",
        "    cout << \"Project Euler #1 (Multiples of 3 & 5)\" << endl;",
        "    for (c = 1; c < 1000; c++) {",
        "        if ((c % 3 == 0) || (c % 5 == 0)) {",
        "            sum += c;",
        "        }",
        "    }",
        "    cout << \"Total Sum = \" << sum << endl;",
        "}"
      ].join("\n"),
      SOUND: [
        "#include <stdio.h>",
        "#include <dos.h>",
        "",
        "void main() {",
        "    int notes[5] = {262, 330, 392, 523, 659};",
        "    int i;",
        "    clrscr();",
        "    printf(\"PC Speaker Synth Test...\\n\");",
        "    for (i = 0; i < 5; i++) {",
        "        printf(\"Freq: %d Hz\\n\", notes[i]);",
        "        sound(notes[i]);",
        "        delay(180);",
        "    }",
        "    nosound();",
        "    printf(\"Complete.\\n\");",
        "}"
      ].join("\n"),
      INPUT: [
        "#include <stdio.h>",
        "#include <conio.h>",
        "",
        "void main() {",
        "    int n, i, fact = 1;",
        "    clrscr();",
        "    printf(\"Enter a number (1-12): \");",
        "    scanf(\"%d\", &n);",
        "    for (i = 1; i <= n; i++) {",
        "        fact = fact * i;",
        "    }",
        "    printf(\"Factorial of %d = %d\\n\", n, fact);",
        "}"
      ].join("\n")
    };

    const escapeHtml = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');

    const toggleOverwrite = () => {
      overwriteMode = !overwriteMode;
      const badge = document.getElementById('ins-badge');
      if (badge) {
        badge.textContent = overwriteMode ? 'OVR' : 'INS';
        badge.style.background = overwriteMode ? '#ffff55' : '#00aaaa';
      }
      updateHighlight();
      editor.focus();
    };

    const updateCursorPos = () => {
      const textUpToCursor = editor.value.substring(0, editor.selectionStart);
      const lines = textUpToCursor.split('\n');
      cursorPos.textContent = lines.length + ':' + (lines[lines.length - 1].length + 1);
    };

    const highlightSingleLine = (rawLine, caretCol = -1) => {
      const tokenRe = /(\/\/[^\n]*)|(#[^\n]*)|("(?:\\.|[^"\\])*")|\b(void|int|long|char|bool|true|false|const|enum|struct|class|public|private|protected|new|delete|nullptr|NULL|sizeof|switch|case|default|do|if|else|for|while|continue|return|break|cout|endl|printf|scanf|clrscr|textcolor|delay|sound|nosound|fpga_poke|fpga_peek|outportb|inportb|initgraph|closegraph|cleardevice|setcolor|setfillstyle|line|rectangle|bar|circle|ellipse|putpixel|mousex|mousey|mouseclick|outtextxy|kbhit|getch)\b|\b(0x[0-9a-fA-F]+|\d+)\b/g;
      const clsMap = new Array(rawLine.length).fill('');
      let m;
      while ((m = tokenRe.exec(rawLine)) !== null) {
        let cls = '';
        if (m[1]) cls = 'sy-com';
        else if (m[2]) cls = 'sy-pp';
        else if (m[3]) cls = 'sy-str';
        else if (m[4]) cls = 'sy-kw';
        else if (m[5]) cls = 'sy-num';
        for (let k = m.index; k < tokenRe.lastIndex; k++) clsMap[k] = cls;
      }

      let out = '';
      for (let idx = 0; idx < rawLine.length; idx++) {
        const ch = escapeHtml(rawLine[idx]);
        const cls = clsMap[idx];
        if (idx === caretCol) {
          const caretCls = overwriteMode ? 'dos-caret' : 'dos-caret ins-mode';
          out += '<span class="' + caretCls + (cls ? ' ' + cls : '') + '">' + ch + '</span>';
        } else if (cls) {
          out += '<span class="' + cls + '">' + ch + '</span>';
        } else {
          out += ch;
        }
      }
      if (caretCol === rawLine.length) {
        const caretCls = overwriteMode ? 'dos-caret' : 'dos-caret ins-mode';
        out += '<span class="' + caretCls + '">&nbsp;</span>';
      }
      return out;
    };

    const updateHighlight = () => {
      const val = editor.value;
      const sel = editor.selectionStart || 0;
      const beforeCaret = val.slice(0, sel).split('\n');
      const caretLine = beforeCaret.length;
      const caretCol = beforeCaret[beforeCaret.length - 1].length;

      const lines = val.split('\n');
      let gutterHtml = '';
      let htmlOut = '';
      for (let i = 0; i < lines.length; i++) {
        const ln = i + 1;
        const isBp = debugBreakpoints.has(ln);
        gutterHtml += `<span class="g-ln${isBp ? ' bp' : ''}" data-ln="${ln}">${isBp ? '●' : ''}${ln}</span>`;
        const lineHtml = highlightSingleLine(lines[i], ln === caretLine ? caretCol : -1);
        if (ln === errorLineNum) {
          htmlOut += '<span class="err-line">' + (lineHtml || ' ') + '</span>\n';
          continue;
        }
        htmlOut += lineHtml + '\n';
      }
      gutter.innerHTML = gutterHtml;
      hl.innerHTML = htmlOut;
      updateCursorPos();
    };

    gutter.addEventListener('click', (e) => {
      const span = e.target.closest('.g-ln');
      if (!span) return;
      const ln = parseInt(span.dataset.ln);
      if (debugBreakpoints.has(ln)) debugBreakpoints.delete(ln); else debugBreakpoints.add(ln);
      updateHighlight();
      msgLog.textContent = (debugBreakpoints.has(ln) ? 'Breakpoint set at line ' : 'Breakpoint cleared at line ') + ln;
    });

    const jumpToLine = (ln) => {
      const lines = editor.value.split('\n');
      let offset = 0;
      for (let i = 0; i < Math.min(ln - 1, lines.length - 1); i++) {
        offset += lines[i].length + 1;
      }
      editor.focus();
      editor.setSelectionRange(offset, offset);
      updateCursorPos();
    };

    editor.addEventListener('input', () => {
      errorLineNum = 0;
      tone(950, 0.014, 'triangle', 0.015);
      updateHighlight();
      openFiles[activeFile] = editor.value;
      dirtyFiles[activeFile] = true;
      renderTabs();
    });
    editor.addEventListener('click', updateHighlight);
    editor.addEventListener('keyup', updateHighlight);
    editor.addEventListener('scroll', () => {
      hl.scrollTop = editor.scrollTop;
      hl.scrollLeft = editor.scrollLeft;
      gutter.scrollTop = editor.scrollTop;
    });

    editor.addEventListener('keydown', (e) => {
      if (e.key === 'Insert') {
        e.preventDefault();
        toggleOverwrite();
        return;
      }
      if (e.key === 'Tab') {
        e.preventDefault();
        const s = editor.selectionStart;
        editor.value = editor.value.substring(0, s) + '    ' + editor.value.substring(editor.selectionEnd);
        editor.selectionStart = editor.selectionEnd = s + 4;
        updateHighlight();
        return;
      }
      if (e.key === 'Enter') {
        e.preventDefault();
        const s = editor.selectionStart;
        const before = editor.value.substring(0, s);
        const lineStart = before.lastIndexOf('\n') + 1;
        const currentLine = before.substring(lineStart);
        const indentMatch = currentLine.match(/^\s*/);
        let indent = indentMatch ? indentMatch[0] : '';
        if (before.trimEnd().endsWith('{')) indent += '    ';
        const insert = '\n' + indent;
        editor.value = before + insert + editor.value.substring(editor.selectionEnd);
        editor.selectionStart = editor.selectionEnd = s + insert.length;
        updateHighlight();
        return;
      }
      if (overwriteMode && e.key.length === 1 && !e.altKey && !e.ctrlKey && !e.metaKey) {
        const s = editor.selectionStart;
        const end = editor.selectionEnd;
        if (s === end && s < editor.value.length && editor.value[s] !== '\n') {
          e.preventDefault();
          editor.value = editor.value.substring(0, s) + e.key + editor.value.substring(s + 1);
          editor.selectionStart = editor.selectionEnd = s + 1;
          openFiles[activeFile] = editor.value;
          dirtyFiles[activeFile] = true;
          updateHighlight();
          renderTabs();
        }
      }
    });

    const closeMenus = () => {
      document.querySelectorAll('.menu-item').forEach(m => m.classList.remove('active'));
    };

    const toggleMenu = (el) => {
      event.stopPropagation();
      tone(700, 0.02, 'triangle', 0.02);
      const wasActive = el.classList.contains('active');
      closeMenus();
      if (!wasActive) el.classList.add('active');
    };

    const showModal = (title, text) => {
      document.getElementById('modal-title').textContent = '╔══ ' + title + ' ══╗';
      document.getElementById('modal-body').textContent = text;
      document.getElementById('modal').style.display = 'flex';
    };

    const closeModal = () => {
      document.getElementById('modal').style.display = 'none';
      if (errorLineNum > 0) {
        jumpToLine(errorLineNum);
        return;
      }
      editor.focus();
    };

    const showDosScreen = () => { dosScreen.style.display = 'flex'; };
    const hideDosScreen = () => {
      stopSpeaker();
      bgiWrap.style.display = 'none';
      dosScreen.style.display = 'none';
      editor.focus();
    };

    const loadSample = (key) => {
      setActiveFile(key + '.CPP', samples[key] || '', true);
      msgLog.textContent = 'Loaded demo: ' + key + '.CPP (' + editor.value.split('\n').length + ' lines). Press Alt+R to Run.';
      closeMenus();
    };

    const showGraphicsGallery = () => {
      closeMenus();
      const body = document.getElementById('modal-body');
      document.getElementById('modal-title').textContent = '╔══ BGI Graphics Demo Gallery ══╗';
      body.innerHTML = '<div style="margin-bottom:8px">Load a sample into the editor, then press Alt+R.</div>';
      const entries = [
        ['ANIM','Animated circles','Frame-by-frame BGI animation using delay() and cleardevice().'],
        ['MOUSE','Mouse drawing','Click or touch inside the graphics canvas to draw circles.'],
        ['BGI','EGA/VGA primitives','Circles, rectangles, fills and color palette.'],
        ['PIANO','Interactive piano','Keyboard-driven graphics and PC speaker demo.']
      ];
      entries.forEach(([key,title,desc]) => {
        const b = document.createElement('button'); b.className='tc-btn';
        b.style.cssText='display:block;width:100%;text-align:left;margin:6px 0;background:#000080';
        b.textContent=title+' — '+desc;
        b.onclick=()=>{ closeModal(); loadSample(key); };
        body.appendChild(b);
      });
      document.getElementById('modal').style.display='flex';
    };

    const templateLibrary = {
      'Pointer Swap & Array': samples.PTR,
      'Class, Ctor & new': samples.OOP,
      'Struct & Class': '#include <stdio.h>\n\nstruct Point {\n    int x;\n    int y;\n};\n\nclass Accumulator {\npublic:\n    int total;\n    void add(int v) {\n        total += v;\n    }\n};\n\nvoid main() {\n    Point pt;\n    pt.x = 3;\n    pt.y = 4;\n    Point* pp = &pt;\n    pp->x *= 2;\n    Accumulator acc;\n    acc.total = 0;\n    acc.add(pp->x + pp->y);\n    printf("Total = %d\\n", acc.total);\n}\n',
      'switch / do-while': '#include <stdio.h>\n\nvoid main() {\n    int i = 1;\n    do {\n        switch (i) {\n            case 1: printf("One\\n"); break;\n            default: printf("Other %d\\n", i); break;\n        }\n        i++;\n    } while (i <= 2);\n}\n',
      'Empty C++ program': '#include <iostream.h>\n#include <conio.h>\n\nvoid main() {\n    clrscr();\n    cout << "Hello, Turbo C++!" << endl;\n}\n',
      'stdio program': '#include <stdio.h>\n\nvoid main() {\n    int value;\n    printf("Enter a number: ");\n    scanf("%d", &value);\n    printf("You entered %d\\n", value);\n}\n',
      'Function example': '#include <stdio.h>\n\nint square(int n) {\n    return n * n;\n}\n\nvoid main() {\n    int value = 5;\n    printf("Square = %d\\n", square(value));\n}\n',
      'For loop': '#include <stdio.h>\n\nvoid main() {\n    int i;\n    for (i = 1; i <= 10; i++) {\n        printf("%d\\n", i);\n    }\n}\n',
      'BGI graphics window': '#include <graphics.h>\n\nvoid main() {\n    int gd = 0, gm = 0;\n    initgraph(&gd, &gm, "");\n    setcolor(14);\n    rectangle(100, 70, 300, 220);\n    circle(200, 145, 55);\n    outtextxy(150, 245, "Hello BGI!");\n    getch();\n    closegraph();\n}\n',
      'Header file': '#ifndef MYUTILS_H\n#define MYUTILS_H\n\nint addNumbers(int a, int b) {\n    return a + b;\n}\n\n#endif\n'
    };
    const showTemplates = () => {
      closeMenus();
      const body = document.getElementById('modal-body');
      document.getElementById('modal-title').textContent = '╔══ Code Templates ══╗';
      body.innerHTML = '<div style="margin-bottom:8px">Insert a starter into the active editor:</div>';
      Object.keys(templateLibrary).forEach((name) => {
        const b = document.createElement('button');
        b.className = 'tc-btn'; b.style.cssText = 'display:block;width:100%;text-align:left;margin:5px 0;background:#000080';
        b.textContent = name;
        b.onclick = () => {
          if (editor.value.trim() && !confirm('Replace the current editor contents with this template?')) return;
          editor.value = templateLibrary[name];
          openFiles[activeFile] = editor.value; dirtyFiles[activeFile] = true;
          updateHighlight(); renderTabs(); closeModal(); editor.focus();
        };
        body.appendChild(b);
      });
      document.getElementById('modal').style.display = 'flex';
    };

    editor.value = '';
    openFiles[activeFile] = '';
    renderTabs();
    updateHighlight();

    const loadRemoteFile = (fn) => {
      floppySeek();
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('LOADFILE::' + fn);
    };

    const sendKeyAscii = (code) => {
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('KEY::' + code);
    };

    const connectWS = () => {
      ws = new WebSocket(`ws://${location.host}/ws`);
      ws.onopen = () => { document.getElementById('ws-stat').textContent = 'LINK: UP'; };
      ws.onclose = () => { document.getElementById('ws-stat').textContent = 'LINK: LOST'; setTimeout(connectWS, 1500); };
      ws.onmessage = (e) => {
        const msg = e.data;
        if (msg.startsWith('OUT:')) {
          dosOut.textContent += msg.slice(4);
          dosOut.scrollTop = dosOut.scrollHeight;
          return;
        }
        if (!msg.startsWith('CMD:')) return;
        const c = msg.slice(4);
        if (c === 'CLS') { dosOut.textContent = ''; dosOut.style.color = '#ffffff'; return; }
        if (c.startsWith('TXTCOLOR:')) {
          const idx = parseInt(c.slice(9)) & 15;
          dosOut.style.color = egaPalette[idx];
          return;
        }
        if (c.startsWith('BGI_')) { handleBgiCmd(c); return; }
        if (c.startsWith('DBG_PAUSE:')) {
          const parts = c.slice(10).split('|');
          const ln = parseInt(parts[0] || '1');
          debugPausedLine = ln; updateDebugLine(ln);
          renderDebugPanels(parts[1] || '', parts[2] || '');
          msgLog.textContent = 'Debugger paused at line ' + ln + '. Use Step (Alt+I) / Continue (Alt+E).';
          return;
        }
        if (c === 'DBG_DONE') { debugPausedLine = 0; updateDebugLine(0); msgLog.textContent = 'Debug session finished.'; return; }
        if (c === 'INPUT') { dosInRow.style.display = 'flex'; dosStdin.focus(); return; }
        if (c === 'RUN') { dosInRow.style.display = 'none'; return; }
        if (c === 'DONE') {
          dosInRow.style.display = 'none';
          stopSpeaker();
          dosOut.textContent += '\nC:\\TC\\BIN>';
          msgLog.textContent = 'Execution finished on PICORV32.';
          return;
        }
        if (c.startsWith('SOUND:')) { pcSpeaker(parseInt(c.slice(6))); return; }
        if (c === 'NOSOUND') { stopSpeaker(); return; }
        if (c.startsWith('COMPILE_OK:')) {
          errorLineNum = 0;
          updateHighlight();
          tone(880, 0.06, 'square', 0.03);
          const lines = editor.value.split('\n').length;
          const fname = document.getElementById('fname-label').textContent;
          msgLog.textContent = `Compiling ${fname}...\nSuccess: ${lines} lines compiled, 0 warnings, 0 errors.`;
          showModal('Compiling ' + fname,
            `Main file : ${fname}\nLines compiled : ${lines}\nWarnings       : 0\nErrors         : 0\n\n      Success : Press OK`);
          return;
        }
        if (c.startsWith('COMPILE_ERR:')) {
          tone(220, 0.14, 'sawtooth', 0.04);
          const errTxt = msg.slice(12);
          const m = errTxt.match(/Line (\d+):/);
          errorLineNum = m ? parseInt(m[1]) : 1;
          updateHighlight();
          const fname = document.getElementById('fname-label').textContent;
          msgLog.textContent = `Compiling ${fname}...\nError ${fname} ${errTxt}`;
          showModal('Message Window - Errors', `Error ${fname} ${errTxt}\n\nPress OK to jump to line ${errorLineNum}.`);
          return;
        }
        if (c.startsWith('FILES:')) {
          const list = c.slice(6).split('|').filter(Boolean);
          const body = document.getElementById('modal-body');
          document.getElementById('modal-title').textContent = '╔══ Project Files / Open Source ══╗';
          body.innerHTML = '';
          if (!list.length) body.textContent = 'No saved source files found on LittleFS.';
          list.forEach(f => {
            const b = document.createElement('button');
            b.className = 'tc-btn'; b.style.cssText = 'display:block;width:100%;text-align:left;margin:4px 0;background:#000080';
            b.textContent = '▶ ' + f;
            b.onclick = () => loadRemoteFile(f);
            body.appendChild(b);
          });
          document.getElementById('modal').style.display = 'flex';
          return;
        }
        if (c.startsWith('DELETED:')) {
          const fn = c.slice(8);
          msgLog.textContent = 'Deleted ' + fn + ' from LittleFS.';
          showModal('Project Deleted', 'Removed ' + fn + ' from LittleFS.');
          return;
        }
        if (c.startsWith('LOADED:')) {
          const sep = c.indexOf('::');
          const fn = c.slice(7, sep);
          const content = c.slice(sep + 2);
          closeModal();
          if (fn.toUpperCase().endsWith('.PRJ')) {
            try {
              const manifest = JSON.parse(content);
              currentProject = manifest.name || fn.replace(/\.PRJ$/i, '');
              projectManifest = Array.isArray(manifest.files) ? manifest.files : [];
              projectQueue = projectManifest.slice();
              msgLog.textContent = 'Opening project ' + currentProject + '...';
              if (projectQueue.length) loadRemoteFile(projectQueue.shift());
              else showModal('Project Manager', 'Project ' + currentProject + ' contains no source files.');
            } catch (e) { showModal('Project Error', 'The project file is not a valid project manifest.'); }
            return;
          }
          const clean = normaliseFileName(fn);
          openFiles[clean] = content;
          delete dirtyFiles[clean];
          if (projectQueue.length) {
            if (activeFile === 'NONAME00.CPP' && !editor.value.trim()) setActiveFile(clean, content, true);
            else { renderTabs(); }
            const next = projectQueue.shift();
            if (next) { loadRemoteFile(next); return; }
          }
          setActiveFile(clean, content, true);
          msgLog.textContent = 'Loaded ' + clean + ' from LittleFS.';
          renderTabs();
          return;
        }
        if (c.startsWith('REGS:')) {
          msgLog.textContent = 'PICORV32 SPI Telemetry:\n' + c.slice(5);
          showModal('PICORV32 Registers (0x00 - 0x0F)', c.slice(5));
        }
      };
    };
    connectWS();

    const updateDebugLine = (ln) => {
      document.querySelectorAll('.debug-current').forEach(el=>el.classList.remove('debug-current'));
      if (ln > 0) {
        editor.dataset.debugLine = String(ln);
        cursorPos.textContent = 'DEBUG ' + ln;
        jumpToLine(ln);
      } else { delete editor.dataset.debugLine; }
    };
    const renderDebugPanels = (varsText, stackText) => {
      lastDebugVars = varsText; lastDebugStack = stackText;
      const pairs = varsText ? varsText.split(',').filter(Boolean) : [];
      const shown = debugWatchNames.length ? pairs.filter(pair => debugWatchNames.includes(pair.split('=')[0])) : pairs;
      const variableLabel = debugWatchNames.length ? 'Watched variables' : 'Variables (all visible)';
      let body = variableLabel + '\n' + (shown.length ? shown.join('\n') : '(no matching variables)') + '\n\nCall stack\n' + (stackText ? stackText.replace(/>/g,'\n') : '(empty)');
      showModal('Debugger — Paused at line ' + debugPausedLine, body);
      const area = document.getElementById('modal-ok').parentNode;
      area.querySelectorAll('.debug-extra').forEach(el => el.remove());
      const step = document.getElementById('modal-ok');
      step.textContent = 'Step (Alt+I)'; step.onclick = () => debugStep();
      const cont = document.createElement('button'); cont.className='tc-btn debug-extra'; cont.textContent='Continue (Alt+E)'; cont.style.marginLeft='8px'; cont.onclick=()=>debugContinue(); area.appendChild(cont);
      const watch = document.createElement('button'); watch.className='tc-btn debug-extra'; watch.textContent='Watch variable'; watch.style.marginLeft='8px';
      watch.onclick=()=>{ const n=prompt('Variable name(s) to watch, comma separated:', debugWatchNames.join(', ')); if(n!==null){debugWatchNames=n.split(',').map(v=>v.trim()).filter(Boolean);renderDebugPanels(lastDebugVars,lastDebugStack);} };
      area.appendChild(watch);
    };
    const toggleBreakpoint = () => {
      closeMenus();
      const ln = editor.value.slice(0, editor.selectionStart).split('\n').length;
      if (debugBreakpoints.has(ln)) debugBreakpoints.delete(ln); else debugBreakpoints.add(ln);
      updateHighlight();
      msgLog.textContent = (debugBreakpoints.has(ln) ? 'Breakpoint set at line ' : 'Breakpoint cleared at line ') + ln;
      return ln;
    };
    const debugRun = () => {
      closeMenus(); rememberActiveFile();
      let src; try { src=buildActiveSource(); } catch(err) { showModal('Project Build Error',err.message); return; }
      if (!ws || ws.readyState !== WebSocket.OPEN) return;
      debugPausedLine=0; errorLineNum=0; showDosScreen(); dosOut.textContent='DEBUG '+activeFile+'\n';
      ws.send('DEBUGRUN::' + Array.from(debugBreakpoints).sort((a,b)=>a-b).join(',') + '::' + src);
    };
    const debugStep = () => { closeMenus(); closeModal(); if(ws&&ws.readyState===WebSocket.OPEN) ws.send('DEBUG_STEP::'); };
    const debugContinue = () => { closeMenus(); closeModal(); if(ws&&ws.readyState===WebSocket.OPEN) ws.send('DEBUG_CONTINUE::'); };

    const compileCode = () => {
      closeMenus();
      let buildSource;
      try { buildSource = buildActiveSource(); }
      catch (err) { showModal('Project Build Error', err.message); return; }
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('COMPILE::' + buildSource);
    };

    const runCode = () => {
      closeMenus();
      bgiWrap.style.display = 'none';
      showDosScreen();
      dosOut.textContent = 'C:\\TC\\BIN>' + document.getElementById('fname-label').textContent.replace('.CPP', '.EXE') + '\n';
      let buildSource;
      try { buildSource = buildActiveSource(); }
      catch (err) { hideDosScreen(); showModal('Project Build Error', err.message); return; }
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('RUN::' + buildSource);
    };

    const stopExec = () => {
      stopSpeaker();
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('BREAK::');
    };

    dosStdin.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') {
        const v = dosStdin.value;
        dosOut.textContent += v + '\n';
        dosStdin.value = '';
        if (ws && ws.readyState === WebSocket.OPEN) ws.send('STDIN::' + v);
      }
    });

    const saveFilePrompt = () => {
      closeMenus(); rememberActiveFile();
      const name = prompt('Save as .CPP, .H or .HPP:', activeFile);
      if (!name) return;
      const clean = normaliseFileName(name);
      if (!sourceExtension(clean) || clean.endsWith('.PRJ')) { showModal('Save File', 'Use a .CPP, .C, .H or .HPP source filename.'); return; }
      if (clean !== activeFile && openFiles[clean] !== undefined && !confirm(clean + ' is already open. Replace its contents?')) return;
      openFiles[clean] = editor.value;
      activeFile = clean;
      document.getElementById('fname-label').textContent = clean;
      floppySeek();
      if (saveOneFile(clean, editor.value)) {
        renderTabs(); msgLog.textContent = 'Saved ' + clean + ' to LittleFS flash.';
        showModal('Turbo C++', 'Saved ' + clean + ' to LittleFS.');
      }
    };

    const openFileModal = () => {
      closeMenus();
      floppySeek();
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('LISTFILES::');
    };

    const helpPages = {
      overview: 'TURBO C++ 3.0 - PICORV32 HELP\n\nAlt+H   Help\nAlt+O   Open\nAlt+S   Save\nAlt+C   Compile\nAlt+R   Run\nAlt+F   Fullscreen\nAlt+U   User screen\nAlt+T   Code templates\nAlt+P   Project manager\nAlt+B   Toggle breakpoint\nAlt+I   Debug Step\nAlt+E   Debug Continue\nAlt+G   Inspect registers\nIns     Toggle INS / OVR',
      language: 'SUPPORTED LANGUAGE SUBSET\n\nTypes: int, long, char, bool, true/false, void, const, enum, struct, class, pointers (*), &\nOOP: class/struct fields, methods, constructors, new / delete, -> and .\nControl flow: if/else, ?: ternary, switch/case/default, for, while, do-while, continue, break, return',
      libraries: 'BUILT-IN LIBRARY COMPATIBILITY\n\nstdio.h: printf(), scanf()\niostream.h: cout, endl\nconio.h: clrscr(), getch(), kbhit()\ndos.h: delay(), sound(), nosound()\ngraphics.h: initgraph(), closegraph(), line(), rectangle(), bar(), circle(), ellipse(), putpixel(), outtextxy(), setcolor(), setfillstyle()\nMouse: mousex(), mousey(), mouseclick()',
      picorv32: 'PICORV32 API\n\nfpga_poke(address, value)  Write a register\nfpga_peek(address)         Read a register\n\nRegisters are accessed over the SPI bridge.',
      limits: 'EXPORTING & INTERPRETER NOTES\n\nExport Active Source downloads .CPP/.H directly.\nExport Project Bundle downloads all tabs as .JSON.\nExport Host C++ + Build Script generates a host-ready C++ file plus build_host.sh / build_host.bat.'
    };
    const showHelp = (page = 'overview') => {
      closeMenus();
      const titles = {overview:'Turbo C++ Help', language:'C/C++ Language Reference', libraries:'Library Reference', picorv32:'PICORV32 API', limits:'Interpreter Notes'};
      showModal(titles[page] || titles.overview, helpPages[page] || helpPages.overview);
    };

    const saveOneFile = (name, content) => {
      if (!ws || ws.readyState !== WebSocket.OPEN) { msgLog.textContent = 'Cannot save: WebSocket is not connected.'; return false; }
      ws.send('SAVE::' + name + '::' + content);
      delete dirtyFiles[name];
      return true;
    };
    const saveAllFiles = () => {
      closeMenus(); rememberActiveFile();
      const names = Object.keys(openFiles);
      if (!names.length) return;
      if (!ws || ws.readyState !== WebSocket.OPEN) { showModal('Save All', 'WebSocket is not connected.'); return; }
      names.forEach(name => saveOneFile(name, openFiles[name]));
      renderTabs();
      msgLog.textContent = 'Saved ' + names.length + ' open file(s) to LittleFS.';
    };
    const newProject = () => {
      closeMenus();
      const name = prompt('Project name:', currentProject || 'MYPROJECT');
      if (!name) return;
      currentProject = name.trim().replace(/[^a-z0-9_-]/gi, '_').toUpperCase().slice(0, 18) || 'MYPROJECT';
      projectManifest = Object.keys(openFiles).filter(n => !n.endsWith('.PRJ'));
      saveProject();
    };
    const deleteProjectPrompt = () => {
      closeMenus();
      const name = prompt('Project name to delete (.PRJ):', currentProject && currentProject !== 'UNTITLED' ? currentProject : '');
      if (!name) return;
      const cleanPrj = normaliseFileName(name.replace(/\.PRJ$/i, '') + '.PRJ');
      if (!confirm('Delete project manifest ' + cleanPrj + ' from LittleFS?')) return;
      if (!ws || ws.readyState !== WebSocket.OPEN) { showModal('Delete Project', 'WebSocket is not connected.'); return; }
      floppySeek();
      ws.send('DELETEFILE::' + cleanPrj);
      if (currentProject + '.PRJ' === cleanPrj) {
        currentProject = 'UNTITLED';
        projectManifest = [];
      }
    };
    const saveProject = () => {
      rememberActiveFile();
      const files = Object.keys(openFiles).filter(n => !n.endsWith('.PRJ'));
      if (!files.length) { showModal('Project Manager', 'Open or create source files before saving a project.'); return; }
      if (!ws || ws.readyState !== WebSocket.OPEN) { showModal('Project Manager', 'WebSocket is not connected.'); return; }
      files.forEach(n => saveOneFile(n, openFiles[n]));
      const manifest = JSON.stringify({name: currentProject, files: files});
      saveOneFile(currentProject + '.PRJ', manifest);
      projectManifest = files;
      renderTabs();
      msgLog.textContent = 'Project ' + currentProject + ' saved with ' + files.length + ' source file(s).';
      showModal('Project Saved', currentProject + '.PRJ\n' + files.join('\n'));
    };
    const projectManager = () => {
      closeMenus(); rememberActiveFile();
      const body = document.getElementById('modal-body');
      document.getElementById('modal-title').textContent = '╔══ Project Manager ══╗';
      body.innerHTML = '';
      const info = document.createElement('div');
      info.textContent = 'Current project: ' + currentProject + ' | Open files: ' + Object.keys(openFiles).length;
      body.appendChild(info);
      const actions = [
        ['Save Project', saveProject],
        ['Export Project Bundle (.JSON)', exportProjectBundle],
        ['Export Host C++ + Build Script', exportHostCppAndScript],
        ['Delete Project...', deleteProjectPrompt],
        ['Add / Open Source File', openFileModal],
        ['New Source File', newFile]
      ];
      actions.forEach(([label, fn]) => { const b=document.createElement('button'); b.className='tc-btn'; b.style.cssText='display:block;width:100%;margin:5px 0;background:#000080'; b.textContent=label; b.onclick=()=>{closeModal();fn();}; body.appendChild(b); });
      const note = document.createElement('div');
      note.style.cssText = 'margin-top:8px;font-size:15px';
      note.textContent = 'Export options download files directly to your host device.';
      body.appendChild(note);
      document.getElementById('modal').style.display = 'flex';
    };
    const expandProjectIncludes = (code, visited = []) => {
      return code.replace(/^\s*#\s*include\s*"([^"\r\n]+)"[^\r\n]*$/gm, (whole, requested) => {
        const target = normaliseFileName(requested);
        if (visited.includes(target)) throw new Error('Circular project include: ' + target);
        const content = openFiles[target];
        if (content === undefined) throw new Error('Header/source file is not open: ' + target + '. Open the project or add this file as a tab.');
        return expandProjectIncludes(content, visited.concat(target));
      });
    };
    const buildActiveSource = () => {
      if (/\.(H|HPP)$/i.test(activeFile)) throw new Error('Select a .CPP or .C program file to compile or run. Header files are included by the main source file.');
      rememberActiveFile();
      return expandProjectIncludes(editor.value);
    };

    const inspectFpga = () => {
      closeMenus();
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('REGS::');
    };

    const newFile = () => {
      closeMenus();
      const suggested = prompt('New source filename (.CPP or .H):', 'NONAME00.CPP');
      if (!suggested) return;
      const clean = normaliseFileName(suggested);
      if (openFiles[clean] !== undefined && !confirm(clean + ' is already open. Replace it?')) return;
      setActiveFile(clean, '', false);
      msgLog.textContent = 'Created new source file ' + clean + '. Save it to LittleFS when ready.';
    };

    const aboutTC = () => {
      closeMenus();
      document.getElementById('modal-title').textContent = '╔══ About Turbo C++ ══╗';
      document.getElementById('modal-body').innerHTML =
        '<div class="tc-about-card">' +
        '<div class="tc-about-hi">TURBO C++ VERSION 3.0</div>' +
        '<div class="tc-about-cy">Copyright (c) 1992 Borland International</div>' +
        '<div style="margin:8px 0;border-top:2px solid #55ffff;padding-top:8px;">' +
        '<div>Target  : <span class="tc-about-hi">PICORV32 RISC-V</span></div>' +
        '<div>Graphics: <span class="tc-about-hi">BGI 640x320</span></div>' +
        '<div>Crafted by <span class="tc-about-hi">Frank Jennings</span></div>' +
        '</div>' +
        '<div class="tc-about-cy" style="font-size:15px;">C++ Subset • Pointers • Classes • BGI</div>' +
        '</div>';
      document.getElementById('modal').style.display = 'flex';
    };

    const toggleZoom = () => {
      closeMenus();
      document.body.classList.toggle('zoom-editor');
      tone(760, 0.03);
    };

    const toggleLines = () => {
      closeMenus();
      document.body.classList.toggle('hide-lines');
      tone(720, 0.03);
    };

    const toggleCrt = () => {
      closeMenus();
      document.body.classList.toggle('crt-mode');
      tone(660, 0.03);
    };

    const toggleSfx = () => {
      closeMenus();
      sfxOn = !sfxOn;
      if (sfxOn) tone(880, 0.04);
    };

    const toggleFullscreen = () => {
      closeMenus();
      const docEl = document.documentElement;
      if (!document.fullscreenElement) {
        if (docEl.requestFullscreen) docEl.requestFullscreen().catch(()=>{});
        return;
      }
      if (document.exitFullscreen) document.exitFullscreen().catch(()=>{});
    };

    const altShortcuts = {
      h: () => showHelp('overview'),
      t: showTemplates,
      c: compileCode,
      r: runCode,
      u: showDosScreen,
      s: saveFilePrompt,
      o: openFileModal,
      n: newFile,
      l: toggleLines,
      g: inspectFpga,
      p: projectManager,
      f: toggleFullscreen,
      b: toggleBreakpoint,
      i: debugStep,
      e: debugContinue,
      v: toggleCrt,
      z: toggleZoom,
      m: toggleSfx
    };

    document.addEventListener('keydown', (e) => {
      if (dosScreen.style.display === 'flex' && dosInRow.style.display !== 'flex') {
        if (e.ctrlKey && e.key.toLowerCase() === 's') { e.preventDefault(); saveAllFiles(); return; }
        if (e.key === 'Escape') {
          stopExec();
          hideDosScreen();
          return;
        }
        if (e.key.length === 1 && !e.altKey && !e.ctrlKey) {
          sendKeyAscii(e.key.toLowerCase().charCodeAt(0));
          return;
        }
      }

      if (e.key === 'Escape') {
        if (dosScreen.style.display === 'flex') {
          hideDosScreen();
          return;
        }
        closeModal();
        return;
      }
      if (!e.altKey || e.ctrlKey || e.metaKey) return;
      const fn = altShortcuts[e.key.toLowerCase()];
      if (fn) {
        e.preventDefault();
        fn();
      }
    });
  </script>
</body>
</html>
)rawliteral";

// --- WebSocket Protocol Handler (Reassembles Multi-Packet Frames > 1436 Bytes) ---
void onWsEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type != WS_EVT_DATA) return;
  AwsFrameInfo* info = (AwsFrameInfo*)arg;
  if (info->opcode != WS_TEXT) return;

  if (info->index == 0) wsBuffer = "";
  for (size_t i = 0; i < len; i++) wsBuffer += (char)data[i];

  if ((info->index + len) < info->len || !info->final) return;

  String msg = wsBuffer;
  wsBuffer = "";

  if (msg.startsWith("BREAK::")) {
    breakFlag = true; debugPaused = false;
    waitingForScanf = false;
  } else if (msg.startsWith("MOUSE::")) {
    String v = msg.substring(7); int a=v.indexOf(','); int b=v.indexOf(',',a+1);
    if (a>0 && b>a) { mousePosX=v.substring(0,a).toInt(); mousePosY=v.substring(a+1,b).toInt(); mouseButtons=v.substring(b+1).toInt(); if (mouseButtons) mouseClickPending = true; }
  } else if (msg.startsWith("DEBUG_STEP::")) {
    debugStepRequested = true; debugPaused = false;
  } else if (msg.startsWith("DEBUG_CONTINUE::")) {
    debugPaused = false; debugStepRequested = false;
  } else if (msg.startsWith("DEBUGRUN::")) {
    int sep = msg.indexOf("::", 10);
    if (sep >= 10 && !isRunning) {
      debugBreakpointsCsv = msg.substring(10, sep);
      sourceCode = msg.substring(sep + 2);
      debugMode = true; debugSessionActive = true; debugPaused = false; debugStepRequested = true;
      runRequested = true;
    }
  } else if (msg.startsWith("KEY::")) {
    lastKeyAscii = msg.substring(5).toInt();
  } else if (msg.startsWith("STDIN::")) {
    scanfValue = msg.substring(7).toInt();
    waitingForScanf = false;
  } else if (msg.startsWith("COMPILE::")) {
    if (!isRunning) breakFlag = false;
    String code = msg.substring(9);
    String errMsg; int errLine;
    if (cEngine.compile(code, errMsg, errLine)) {
      dosCmd("COMPILE_OK:");
    } else {
      dosCmd("COMPILE_ERR:Line " + String(errLine) + ": " + errMsg);
    }
  } else if (msg.startsWith("RUN::")) {
    if (!isRunning) {
      sourceCode = msg.substring(5);
      runRequested = true;
    }
  } else if (msg.startsWith("SAVE::")) {
    int sep = msg.indexOf("::", 6);
    if (sep > 6) {
      String fn = "/" + msg.substring(6, sep);
      String body = msg.substring(sep + 2);
      File f = LittleFS.open(fn, "w");
      if (f) { f.print(body); f.close(); }
    }
  } else if (msg.startsWith("DELETEFILE::")) {
    String fn = msg.substring(12);
    if (!fn.startsWith("/")) fn = "/" + fn;
    LittleFS.remove(fn);
    String cleanName = fn.startsWith("/") ? fn.substring(1) : fn;
    dosCmd("DELETED:" + cleanName);
  } else if (msg.startsWith("LISTFILES::")) {
    String list = "";
    File root = LittleFS.open("/");
    File f = root.openNextFile();
    while (f) {
      String fn = String(f.name());
      String upper = fn; upper.toUpperCase();
      if (upper.endsWith(".CPP") || upper.endsWith(".C") || upper.endsWith(".H") || upper.endsWith(".HPP") || upper.endsWith(".PRJ")) list += fn + "|";
      f = root.openNextFile();
    }
    dosCmd("FILES:" + list);
  } else if (msg.startsWith("LOADFILE::")) {
    String fn = msg.substring(10);
    if (!fn.startsWith("/")) fn = "/" + fn;
    File f = LittleFS.open(fn, "r");
    if (f) {
      String content = f.readString();
      f.close();
      String cleanName = fn.startsWith("/") ? fn.substring(1) : fn;
      dosCmd("LOADED:" + cleanName + "::" + content);
    }
  } else if (msg.startsWith("REGS::")) {
    String dump = "";
    for (int i = 0; i < 16; i++) {
      fpgaRegs[i] = fpgaXferReg(i, 0, false);
      char b[24];
      sprintf(b, "0x%02X: 0x%02X  ", i, fpgaRegs[i]);
      dump += b;
      if ((i + 1) % 4 == 0) dump += "\n";
    }
    dosCmd("REGS:" + dump);
  }
}

void setup() {
  Serial.begin(115200);

  if (LittleFS.begin(true)) {
    File f = LittleFS.open("/bitstream.bin", "w");
    if (f) {
      f.write(shrike_picorv32_bin, shrike_picorv32_bin_len);
      f.close();
    }
    File hf = LittleFS.open("/index.html", "w");
    if (hf) {
      hf.write((const uint8_t*)index_html, strlen_P(index_html));
      hf.close();
    }
  }

  fpga.begin();
  fpga.flash("/bitstream.bin", shrike_picorv32_bin_len);
  delay(100);

  setupWiFiBridge();

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/favicon.ico", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send_P(200, "image/svg+xml", tc_favicon_svg);
  });
  server.on("/download", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (!request->hasParam("file")) {
      request->send(400, "text/plain", "Missing file param");
      return;
    }
    String fn = request->getParam("file")->value();
    if (!fn.startsWith("/")) fn = "/" + fn;
    if (!LittleFS.exists(fn)) {
      request->send(404, "text/plain", "File not found");
      return;
    }
    AsyncWebServerResponse* resp = request->beginResponse(LittleFS, fn, "application/octet-stream", true);
    request->send(resp);
  });
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (LittleFS.exists("/index.html")) {
      request->send(LittleFS, "/index.html", "text/html");
    } else {
      request->send_P(200, "text/html", index_html);
    }
  });
  server.begin();
}

void loop() {
  ws.cleanupClients();
  if (runRequested) {
    runRequested = false;
    isRunning = true;
    breakFlag = false;
    lastKeyAscii = 0;
    cEngine.run(sourceCode);
    isRunning = false;
    if (debugSessionActive) dosCmd("DBG_DONE");
    debugSessionActive = false; debugMode = false; debugPaused = false;
    breakFlag = false;
    waitingForScanf = false;
    dosCmd("DONE");
  }
  delay(1);
}
