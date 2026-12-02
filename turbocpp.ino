#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <SPI.h>
#include <LittleFS.h>
#include <Shrike.h>
#include "bitstream.h"

// Wi-Fi Access Point Credentials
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

// --- Embedded C / C++ Subset Interpreter + Syntax Validator ---
#define MAX_VARS 64
#define MAX_ARRAYS 8
#define MAX_FUNCS 16

struct CVar {
  String name;
  long val;
  int scope;
};

struct CArray {
  String name;
  long data[64];
  int size;
};

struct CFunc {
  String name;
  String params[6];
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
  long returnVal;

  bool dryRun;
  bool hasError;
  String compileErrMsg;
  int compileErrLine;

  CVar vars[MAX_VARS];
  int varCount;
  CArray arrays[MAX_ARRAYS];
  int arrayCount;
  CFunc funcs[MAX_FUNCS];
  int funcCount;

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

  bool varExists(const String& name) {
    for (int i = varCount - 1; i >= 0; i--) {
      if (vars[i].name == name) return true;
    }
    return false;
  }

  long getVar(const String& name) {
    for (int i = varCount - 1; i >= 0; i--) {
      if (vars[i].name == name) return vars[i].val;
    }
    return 0;
  }

  void setVar(const String& name, long val, bool createLocal = false) {
    if (!createLocal) {
      for (int i = varCount - 1; i >= 0; i--) {
        if (vars[i].name == name) { vars[i].val = val; return; }
      }
    }
    if (varCount < MAX_VARS) {
      vars[varCount++] = {name, val, currentScope};
    }
  }

  void popScope(int targetScope) {
    while (varCount > 0 && vars[varCount - 1].scope > targetScope) varCount--;
  }

  CArray* getArray(const String& name) {
    for (int i = 0; i < arrayCount; i++) {
      if (arrays[i].name == name) return &arrays[i];
    }
    return nullptr;
  }

  bool isBuiltinFunc(const String& id) {
    return (id == "fpga_peek" || id == "fpga_xfer" || id == "inportb" ||
            id == "millis" || id == "rand" || id == "abs");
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
        while (p < len && src[p] != '"') { if (src[p] == '\\') p++; p++; }
      } else if (src[p] == '{') depth++;
      else if (src[p] == '}') depth--;
      p++;
    }
    return p;
  }

  long evalPrimary() {
    skipWS();
    if (matchChar('(')) {
      long v = evalOr();
      expectChar(')', "Missing ')' in expression");
      return v;
    }
    if (matchChar('-')) return -evalPrimary();
    if (matchChar('!')) return !evalPrimary();
    if (matchChar('~')) return ~evalPrimary();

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
          if (argc < 8) args[argc++] = evalOr();
        } while (matchChar(','));
        expectChar(')', "Function call missing ')'");
      }

      if (!isBuiltinFunc(id) && !isUserFunc(id)) {
        fail("Call to undefined function '" + id + "'");
        return 0;
      }

      if (dryRun) return 0;

      if (id == "fpga_peek" && argc >= 1) {
        uint8_t a = args[0] & 0x0F;
        fpgaRegs[a] = fpgaXferReg(a, 0, false);
        return fpgaRegs[a];
      }
      if (id == "fpga_xfer" && argc >= 1) {
        return SPI.transfer((uint8_t)args[0]);
      }
      if (id == "inportb" && argc >= 1) {
        pinMode(args[0], INPUT);
        return digitalRead(args[0]);
      }
      if (id == "millis") return (long)millis();
      if (id == "rand") return random(0, 32767);
      if (id == "abs" && argc >= 1) return abs(args[0]);

      for (int i = 0; i < funcCount; i++) {
        if (funcs[i].name == id) {
          int savedPos = pos;
          int savedScope = currentScope;
          currentScope++;
          for (int p = 0; p < funcs[i].paramCount; p++) {
            setVar(funcs[i].params[p], (p < argc) ? args[p] : 0, true);
          }
          pos = funcs[i].bodyStart;
          returning = false;
          returnVal = 0;
          execBlock(funcs[i].bodyEnd);
          long res = returnVal;
          returning = false;
          popScope(savedScope);
          currentScope = savedScope;
          pos = savedPos;
          return res;
        }
      }
      return 0;
    }

    if (matchChar('[')) {
      long idx = evalOr();
      expectChar(']', "Missing ']' in array subscript");
      CArray* arr = getArray(id);
      if (!arr) { fail("Undefined symbol '" + id + "'"); return 0; }
      if (!dryRun && idx >= 0 && idx < arr->size) return arr->data[idx];
      return 0;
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
      if (src[pos] == '+' && src[pos + 1] != '+' && src[pos + 1] != '=') { pos++; v += evalMul(); }
      else if (src[pos] == '-' && src[pos + 1] != '-' && src[pos + 1] != '=') { pos++; v -= evalMul(); }
      else break;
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

  long evalExpr() {
    return evalOr();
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
    if (!matchChar('<') || !matchChar('<')) {
      fail("Expected '<<' after cout");
      return;
    }
    pos -= 2;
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

  void execStatement() {
    if (breakFlag || returning || hasError) return;
    skipWS();
    if (pos >= len) return;

    if (matchChar(';')) return;

    if (matchChar('{')) {
      int endB = findMatchingBrace(pos);
      int savedScope = currentScope++;
      execBlock(endB - 1);
      popScope(savedScope);
      currentScope = savedScope;
      pos = endB;
      return;
    }

    if (match("int") || match("long") || match("char")) {
      do {
        String vName = parseIdent();
        if (vName.length() == 0) { fail("Declaration syntax error"); return; }
        if (matchChar('[')) {
          int sz = evalExpr();
          expectChar(']', "Array declaration missing ']'");
          if (arrayCount < MAX_ARRAYS && sz > 0 && sz <= 64) {
            arrays[arrayCount].name = vName;
            arrays[arrayCount].size = sz;
            memset(arrays[arrayCount].data, 0, sizeof(arrays[arrayCount].data));
            if (matchChar('=') && expectChar('{', "Expected '{' in array initializer")) {
              int idx = 0;
              do {
                long val = evalExpr();
                if (idx < sz) arrays[arrayCount].data[idx++] = val;
              } while (matchChar(','));
              expectChar('}', "Missing '}' in array initializer");
            }
            arrayCount++;
          }
        } else {
          long initVal = 0;
          if (matchChar('=')) initVal = evalExpr();
          setVar(vName, initVal, true);
        }
      } while (matchChar(','));
      expectChar(';', "Declaration missing ;");
      return;
    }

    if (match("return")) {
      skipWS();
      if (src[pos] != ';') returnVal = evalExpr();
      expectChar(';', "Statement missing ;");
      returning = true;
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
      while (cond && !breakFlag && !returning) {
        pos = bodyPos;
        execStatement();
        yield();
        pos = condPos;
        cond = evalExpr();
        matchChar(')');
      }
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
      while (cond && !breakFlag && !returning) {
        pos = bodyPos;
        execStatement();
        yield();
        if (breakFlag || returning) break;
        pos = iterPos;
        skipWS();
        if (src[pos] != ')') evalAssignmentOrExpr();
        pos = condPos;
        skipWS();
        cond = (src[pos] != ';') ? evalExpr() : 1;
      }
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

    evalAssignmentOrExpr();
    expectChar(';', "Statement missing ;");
  }

  void evalAssignmentOrExpr() {
    skipWS();
    int save = pos;
    String id = parseIdent();
    if (id.length() > 0) {
      if (matchChar('[')) {
        long idx = evalExpr();
        expectChar(']', "Missing ']'");
        if (matchChar('=')) {
          CArray* arr = getArray(id);
          if (!arr) { fail("Undefined symbol '" + id + "'"); return; }
          long val = evalExpr();
          if (!dryRun && idx >= 0 && idx < arr->size) arr->data[idx] = val;
          return;
        }
      } else {
        skipWS();
        if (src[pos] == '=' && src[pos + 1] != '=') {
          pos++;
          if (!varExists(id)) { fail("Undefined symbol '" + id + "'"); return; }
          long val = evalExpr();
          if (!dryRun) setVar(id, val);
          return;
        } else if (src[pos] == '+' && src[pos + 1] == '=') {
          pos += 2;
          if (!varExists(id)) { fail("Undefined symbol '" + id + "'"); return; }
          long val = evalExpr();
          if (!dryRun) setVar(id, getVar(id) + val);
          return;
        } else if (src[pos] == '-' && src[pos + 1] == '=') {
          pos += 2;
          if (!varExists(id)) { fail("Undefined symbol '" + id + "'"); return; }
          long val = evalExpr();
          if (!dryRun) setVar(id, getVar(id) - val);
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
    while (pos < endPos && !breakFlag && !returning && !hasError) {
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

public:
  bool compile(const String& code, String& outMsg, int& errLine) {
    src = code.c_str();
    len = code.length();
    pos = 0;
    currentLine = 1;
    funcCount = 0;
    hasError = false;
    compileErrMsg = "";
    compileErrLine = 0;

    int braceDepth = 0, parenDepth = 0, bracketDepth = 0;
    bool inStr = false;
    int lineTrack = 1;
    for (int i = 0; i < len; i++) {
      if (src[i] == '\n') {
        if (inStr) { errLine = lineTrack; outMsg = "Unterminated string constant"; return false; }
        lineTrack++;
      }
      if (src[i] == '"' && (i == 0 || src[i - 1] != '\\')) inStr = !inStr;
      if (!inStr) {
        if (src[i] == '/' && src[i + 1] == '/') { while (i < len && src[i] != '\n') i++; lineTrack++; continue; }
        if (src[i] == '{') braceDepth++;
        else if (src[i] == '}') {
          braceDepth--;
          if (braceDepth < 0) { errLine = lineTrack; outMsg = "Unexpected '}'"; return false; }
        } else if (src[i] == '(') parenDepth++;
        else if (src[i] == ')') {
          parenDepth--;
          if (parenDepth < 0) { errLine = lineTrack; outMsg = "Unexpected ')'"; return false; }
        } else if (src[i] == '[') bracketDepth++;
        else if (src[i] == ']') {
          bracketDepth--;
          if (bracketDepth < 0) { errLine = lineTrack; outMsg = "Unexpected ']'"; return false; }
        }
      }
    }
    if (inStr) { errLine = lineTrack; outMsg = "Unterminated string constant"; return false; }
    if (braceDepth != 0) { errLine = lineTrack; outMsg = "Compound statement missing '}'"; return false; }
    if (parenDepth != 0) { errLine = lineTrack; outMsg = "Function call missing ')'"; return false; }
    if (bracketDepth != 0) { errLine = lineTrack; outMsg = "Array subscript missing ']'"; return false; }

    pos = 0;
    currentLine = 1;
    while (pos < len) {
      skipWS();
      if (pos >= len) break;
      int declLine = currentLine;
      if (match("void") || match("int") || match("long") || match("char")) {
        String fname = parseIdent();
        if (fname.length() == 0) { errLine = declLine; outMsg = "Declaration syntax error"; return false; }
        if (matchChar('(') && funcCount < MAX_FUNCS) {
          CFunc& fn = funcs[funcCount];
          fn.name = fname;
          fn.paramCount = 0;
          skipWS();
          if (!matchChar(')')) {
            do {
              if (!match("int") && !match("long") && !match("char")) {
                errLine = currentLine; outMsg = "Parameter type missing in '" + fname + "'"; return false;
              }
              String p = parseIdent();
              if (p.length() > 0 && fn.paramCount < 6) fn.params[fn.paramCount++] = p;
            } while (matchChar(','));
            if (!matchChar(')')) { errLine = currentLine; outMsg = "Missing ')' in function header"; return false; }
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
            errLine = currentLine; outMsg = "Expected '{' after function header"; return false;
          }
        } else {
          errLine = declLine; outMsg = "Declaration terminated incorrectly"; return false;
        }
      } else {
        String bad = parseIdent();
        errLine = declLine;
        outMsg = (bad.length() > 0) ? ("Declaration syntax error near '" + bad + "'") : "Unexpected character at file scope";
        return false;
      }
    }

    bool hasMain = false;
    for (int i = 0; i < funcCount; i++) {
      if (funcs[i].name == "main") hasMain = true;
    }
    if (!hasMain) { errLine = lineTrack; outMsg = "Undefined symbol _main"; return false; }

    dryRun = true;
    for (int i = 0; i < funcCount; i++) {
      varCount = 0;
      arrayCount = 0;
      currentScope = 1;
      returning = false;
      for (int p = 0; p < funcs[i].paramCount; p++) {
        setVar(funcs[i].params[p], 0, true);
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
    dryRun = false;
    hasError = false;
    varCount = 0;
    arrayCount = 0;
    currentScope = 0;
    returning = false;
    for (int i = 0; i < funcCount; i++) {
      if (funcs[i].name == "main") {
        pos = funcs[i].bodyStart;
        currentLine = lineAtOffset(pos);
        execBlock(funcs[i].bodyEnd);
        break;
      }
    }
  }
};

MiniCInterpreter cEngine;

// --- Classic Borland Turbo C++ 3.0 IDE Web UI (Browser-Safe Shortcuts + Subtle Scanlines) ---
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
  <title>Turbo C++ 3.0 // SHRIKE-FI</title>
  <style>
    * { box-sizing: border-box; user-select: none; }
    body {
      margin: 0; height: 100dvh; background: #000;
      font-family: 'Courier New', Courier, monospace;
      display: flex; flex-direction: column; overflow: hidden;
    }

    body.crt-mode::after {
      content: ""; position: fixed; inset: 0; pointer-events: none; z-index: 999;
      background: linear-gradient(rgba(18,16,16,0) 50%, rgba(0,0,0,0.07) 50%);
      background-size: 100% 3px;
      box-shadow: inset 0 0 36px rgba(0,0,0,0.28);
    }

    #dos-boot {
      position: fixed; inset: 0; background: #000; color: #cccccc;
      padding: 18px; font-size: 15px; line-height: 1.45;
      z-index: 500; white-space: pre-wrap;
    }

    #menubar {
      background: #aaaaaa; color: #000; height: 24px;
      display: flex; align-items: center; padding: 0 8px;
      font-size: 14px; font-weight: bold; gap: 14px;
    }
    .menu-item { cursor: pointer; padding: 1px 6px; position: relative; }
    .menu-item:hover, .menu-item.active { background: #00aa00; color: #fff; }
    .hk { color: #aa0000; }
    .menu-item:hover .hk { color: #ffff55; }

    .dropdown {
      display: none; position: absolute; top: 22px; left: 0;
      background: #aaaaaa; color: #000; border: 2px solid #000;
      box-shadow: 6px 6px 0 rgba(0,0,0,0.75); min-width: 235px; z-index: 50;
      padding: 4px 0;
    }
    .menu-item.active .dropdown { display: block; }
    .dd-row {
      padding: 4px 12px; display: flex; justify-content: space-between;
      font-size: 13px; cursor: pointer;
    }
    .dd-row:hover { background: #00aa00; color: #fff; }
    .dd-sep { border-top: 1px solid #555; margin: 3px 6px; }

    #desktop {
      flex: 1; background: #0000aa; padding: 4px;
      display: flex; flex-direction: column; position: relative; overflow: hidden;
      gap: 4px;
    }

    #win-frame {
      flex: 1; border: 2px solid #55ffff; position: relative;
      display: flex; flex-direction: column; overflow: hidden;
      box-shadow: 4px 4px 0 rgba(0,0,0,0.45);
    }
    #win-title {
      background: #0000aa; color: #ffffff; text-align: center;
      font-size: 13px; font-weight: bold; padding: 2px 8px;
      border-bottom: 1px solid #55ffff; display: flex; justify-content: space-between;
    }
    .win-glyph { color: #55ff55; }

    #editor-body {
      flex: 1; display: flex; position: relative; overflow: hidden;
      background: #0000aa;
    }
    #gutter {
      width: 44px; background: #000080; color: #55aaaa;
      border-right: 1px solid #00aaaa; padding: 10px 6px 10px 0;
      text-align: right; font-size: 15px; line-height: 1.38;
      overflow: hidden; white-space: pre; flex-shrink: 0;
    }
    body.hide-lines #gutter { display: none; }

    #editor-wrap {
      flex: 1; position: relative; overflow: hidden; background: #0000aa;
    }
    #highlight-layer, #code-input {
      position: absolute; inset: 0; margin: 0; padding: 10px 12px;
      font-family: 'Courier New', Courier, monospace;
      font-size: 15px; line-height: 1.38; letter-spacing: 0;
      white-space: pre; overflow: auto; border: none; outline: none;
      tab-size: 4;
    }
    #highlight-layer {
      color: #ffff55; pointer-events: none; z-index: 1;
    }
    #code-input {
      background: transparent; color: transparent; caret-color: #ffffff;
      resize: none; z-index: 2; user-select: text;
    }
    .sy-kw { color: #ffffff; font-weight: bold; }
    .sy-pp { color: #55ff55; }
    .sy-str { color: #55ffff; }
    .sy-num { color: #ff55ff; }
    .sy-com { color: #aaaaaa; font-style: italic; }
    .err-line {
      background: #aa0000; color: #ffffff !important;
      display: inline-block; width: 100%;
    }

    #win-footer {
      background: #0000aa; color: #55ffff; font-size: 12px;
      padding: 2px 10px; border-top: 1px solid #55ffff;
      display: flex; justify-content: space-between;
    }

    #msg-pane {
      height: 82px; background: #00aaaa; color: #000000;
      border: 2px solid #ffffff; display: flex; flex-direction: column;
      box-shadow: 4px 4px 0 rgba(0,0,0,0.45);
    }
    #msg-title {
      background: #00aaaa; color: #ffffff; text-align: center;
      font-size: 12px; font-weight: bold; border-bottom: 1px solid #ffffff;
      padding: 1px 6px; display: flex; justify-content: space-between;
    }
    #msg-log {
      flex: 1; padding: 4px 10px; font-size: 12px; font-weight: bold;
      overflow-y: auto; white-space: pre-wrap; color: #000055;
    }

    #statusbar {
      background: #aaaaaa; color: #000; height: 26px;
      display: flex; align-items: center; padding: 0 6px;
      font-size: 12px; font-weight: bold; gap: 6px; overflow-x: auto;
      justify-content: space-between;
    }
    .sb-group { display: flex; align-items: center; gap: 6px; }
    .sb-btn { cursor: pointer; padding: 2px 5px; white-space: nowrap; }
    .sb-btn:active { background: #00aa00; color: #fff; }

    .modal-backdrop {
      display: none; position: absolute; inset: 0;
      background: rgba(0,0,0,0.45); z-index: 100;
      justify-content: center; align-items: center;
    }
    .modal-box {
      background: #aaaaaa; color: #000; border: 2px solid #ffffff;
      box-shadow: 10px 10px 0 #000; min-width: 320px; max-width: 92vw;
      padding: 4px;
    }
    .modal-inner { border: 2px solid #000; padding: 12px 16px; }
    .modal-title {
      background: #000080; color: #fff; text-align: center;
      font-weight: bold; padding: 2px; margin: -12px -16px 10px -16px;
    }
    .tc-btn {
      background: #00aa00; color: #fff; border: none;
      padding: 5px 16px; font-family: inherit; font-weight: bold;
      box-shadow: 3px 3px 0 #000; cursor: pointer; margin-top: 10px;
    }
    .tc-btn:active { transform: translate(2px, 2px); box-shadow: 1px 1px 0 #000; }

    #dos-screen {
      display: none; position: fixed; inset: 0; background: #000000;
      color: #cccccc; font-family: 'Courier New', Courier, monospace;
      padding: 14px; flex-direction: column; z-index: 200;
    }
    #dos-output {
      flex: 1; overflow-y: auto; white-space: pre-wrap;
      font-size: 15px; line-height: 1.38; user-select: text;
    }
    #dos-input-row {
      display: none; align-items: center; margin-top: 6px;
      border-top: 1px dashed #444; padding-top: 4px;
    }
    #dos-stdin {
      background: transparent; border: none; color: #55ff55;
      font-family: inherit; font-size: 15px; outline: none; flex: 1;
    }
    #dos-bar {
      background: #0000aa; color: #ffff55; padding: 4px 10px;
      font-size: 12px; display: flex; justify-content: space-between;
      margin-top: 8px;
    }
  </style>
</head>
<body class="crt-mode">
  <div id="dos-boot"></div>

  <div id="menubar">
    <div class="menu-item" onclick="toggleMenu(this)">&#8801;
      <div class="dropdown">
        <div class="dd-row" onclick="aboutTC()"><span>About Turbo C++...</span><span>Alt+H</span></div>
        <div class="dd-sep"></div>
        <div class="dd-row" onclick="loadSample('FPGA')"><span>Demo: FPGA Bus Sweep</span></div>
        <div class="dd-row" onclick="loadSample('EULER')"><span>Demo: Project Euler #1</span></div>
        <div class="dd-row" onclick="loadSample('SOUND')"><span>Demo: PC Speaker Synth</span></div>
        <div class="dd-row" onclick="loadSample('INPUT')"><span>Demo: Interactive scanf()</span></div>
      </div>
    </div>
    <div class="menu-item" onclick="toggleMenu(this)"><span class="hk">F</span>ile
      <div class="dropdown">
        <div class="dd-row" onclick="newFile()"><span>New</span><span>Alt+N</span></div>
        <div class="dd-row" onclick="openFileModal()"><span>Open...</span><span>Alt+O</span></div>
        <div class="dd-row" onclick="saveFilePrompt()"><span>Save</span><span>Alt+S</span></div>
        <div class="dd-sep"></div>
        <div class="dd-row" onclick="toggleFullscreen()"><span>Fullscreen</span><span>Alt+F</span></div>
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
        <div class="dd-row" onclick="inspectFpga()"><span>Inspect FPGA Regs</span><span>Alt+G</span></div>
        <div class="dd-row" onclick="toggleLines()"><span>Toggle Line Numbers</span><span>Alt+L</span></div>
        <div class="dd-row" onclick="toggleCrt()"><span>Toggle VGA Scanlines</span></div>
      </div>
    </div>
  </div>

  <div id="desktop" onclick="closeMenus()">
    <div id="win-frame">
      <div id="win-title">
        <span class="win-glyph">[&#9632;]</span>
        <span id="fname-label">NONAME00.CPP</span>
        <span class="win-glyph">[&#8597;]</span>
      </div>
      <div id="editor-body">
        <div id="gutter">1</div>
        <div id="editor-wrap">
          <pre id="highlight-layer" aria-hidden="true"></pre>
          <textarea id="code-input" spellcheck="false" autocomplete="off" autocapitalize="off"></textarea>
        </div>
      </div>
      <div id="win-footer">
        <span id="cursor-pos">1:1</span>
        <span>SHRIKE-FI // PICORV32 RISC-V BRIDGE</span>
        <span id="ws-stat">LINK: UP</span>
      </div>
    </div>

    <div id="msg-pane">
      <div id="msg-title">
        <span>[&#9632;]</span>
        <span>Message</span>
        <span>[&#8595;]</span>
      </div>
      <div id="msg-log">Borland Turbo C++ Version 3.0  Copyright (c) 1992 Borland International&#10;Ready. Press Alt+C to Compile or Alt+R to Run on Shrike-Fi.</div>
    </div>

    <div id="modal" class="modal-backdrop">
      <div class="modal-box">
        <div class="modal-inner">
          <div class="modal-title" id="modal-title">Compiling</div>
          <div id="modal-body" style="font-size:13px; line-height:1.5; white-space:pre-wrap;"></div>
          <div style="text-align:center;">
            <button class="tc-btn" id="modal-ok" onclick="closeModal()">OK</button>
          </div>
        </div>
      </div>
    </div>
  </div>

  <div id="statusbar">
    <div class="sb-group">
      <span class="sb-btn" onclick="aboutTC()"><span class="hk">Alt+H</span> Help</span>
      <span class="sb-btn" onclick="saveFilePrompt()"><span class="hk">Alt+S</span> Save</span>
      <span class="sb-btn" onclick="openFileModal()"><span class="hk">Alt+O</span> Open</span>
      <span class="sb-btn" onclick="compileCode()"><span class="hk">Alt+C</span> Compile</span>
      <span class="sb-btn" onclick="runCode()"><span class="hk">Alt+R</span> Run</span>
      <span class="sb-btn" onclick="showDosScreen()"><span class="hk">Alt+U</span> UserScr</span>
    </div>
    <div class="sb-group">
      <span class="sb-btn" onclick="toggleLines()"><span class="hk">Alt+L</span> Lines</span>
      <span class="sb-btn" onclick="toggleCrt()"><span class="hk">CRT</span></span>
      <span class="sb-btn" id="sfx-btn" onclick="toggleSfx()"><span class="hk">SFX:ON</span></span>
      <span class="sb-btn" onclick="toggleFullscreen()"><span class="hk">Alt+F</span> Full</span>
    </div>
  </div>

  <div id="dos-screen">
    <div id="dos-output">C:\TC\BIN&gt;</div>
    <div id="dos-input-row">
      <span style="color:#55ff55;">&gt;&nbsp;</span>
      <input id="dos-stdin" type="text" autocomplete="off">
    </div>
    <div id="dos-bar">
      <span>DOS SHELL // SHRIKE-FI CONSOLE</span>
      <span>
        <button class="tc-btn" style="margin:0; padding:2px 8px; background:#aa0000;" onclick="stopExec()">BREAK</button>
        <button class="tc-btn" style="margin:0; padding:2px 8px;" onclick="hideDosScreen()">RETURN TO IDE (ESC)</button>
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
    let ws;
    let sfxOn = true;
    let errorLineNum = 0;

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
      "SHRIKE-FI SPI BRIDGE DRIVER V1.0 LOADED.",
      "PICORV32 RISC-V CO-PROCESSOR DETECTED AT PORT 0x00-0x0F.",
      "",
      "C:\\>CD TC\\BIN",
      "C:\\TC\\BIN>TC.EXE"
    ];
    let bootIdx = 0;
    const runDosBoot = () => {
      if (bootIdx < bootSeq.length) {
        dosBoot.textContent += bootSeq[bootIdx++] + "\n";
        setTimeout(runDosBoot, 110);
      } else {
        setTimeout(() => { dosBoot.style.display = 'none'; editor.focus(); }, 220);
      }
    };
    runDosBoot();

    const samples = {
      FPGA: `#include <stdio.h>\n#include <dos.h>\n#include <shrike.h>\n\n// Turbo C++ 3.0 - Shrike-Fi ForgeFPGA Register Sweep\nvoid main() {\n    int i, val;\n    clrscr();\n    printf("BORLAND TURBO C++ 3.0 // SHRIKE-FI\\n");\n    printf("==================================\\n");\n    for (i = 0; i < 8; i++) {\n        val = (i + 1) * 17;\n        fpga_poke(i, val);\n        printf("FPGA REG[0x%02X] -> 0x%02X (%d)\\n", i, fpga_peek(i), val);\n        delay(80);\n    }\n    printf("\\nDone! Press ESC to return to IDE.");\n}`,
      EULER: `#include <iostream.h>\n#include <conio.h>\n\nvoid main() {\n    int c, sum = 0;\n    clrscr();\n    cout << "Project Euler #1 (Multiples of 3 & 5)" << endl;\n    for (c = 1; c < 1000; c++) {\n        if ((c % 3 == 0) || (c % 5 == 0)) {\n            sum += c;\n        }\n    }\n    cout << "Total Sum = " << sum << endl;\n}`,
      SOUND: `#include <stdio.h>\n#include <dos.h>\n\nvoid main() {\n    int notes[5] = {262, 330, 392, 523, 659};\n    int i;\n    clrscr();\n    printf("PC Speaker Synth Test...\\n");\n    for (i = 0; i < 5; i++) {\n        printf("Freq: %d Hz\\n", notes[i]);\n        sound(notes[i]);\n        delay(180);\n    }\n    nosound();\n    printf("Complete.\\n");\n}`,
      INPUT: `#include <stdio.h>\n#include <conio.h>\n\nvoid main() {\n    int n, i, fact = 1;\n    clrscr();\n    printf("Enter a number (1-12): ");\n    scanf("%d", &n);\n    for (i = 1; i <= n; i++) {\n        fact = fact * i;\n    }\n    printf("Factorial of %d = %d\\n", n, fact);\n}`
    };

    const escapeHtml = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');

    const updateCursorPos = () => {
      const textUpToCursor = editor.value.substring(0, editor.selectionStart);
      const lines = textUpToCursor.split('\n');
      cursorPos.textContent = lines.length + ':' + (lines[lines.length - 1].length + 1);
    };

    const highlightSingleLine = (rawLine) => {
      const tokenRe = /(\/\/[^\n]*)|(#[^\n]*)|("(?:\\.|[^"\\])*")|\b(void|int|long|char|if|else|for|while|return|cout|endl|printf|scanf|clrscr|delay|sound|nosound|fpga_poke|fpga_peek|outportb|inportb)\b|\b(0x[0-9a-fA-F]+|\d+)\b/g;
      let out = '';
      let lastIdx = 0;
      let m;
      while ((m = tokenRe.exec(rawLine)) !== null) {
        out += escapeHtml(rawLine.slice(lastIdx, m.index));
        const esc = escapeHtml(m[0]);
        if (m[1]) out += '<span class="sy-com">' + esc + '</span>';
        else if (m[2]) out += '<span class="sy-pp">' + esc + '</span>';
        else if (m[3]) out += '<span class="sy-str">' + esc + '</span>';
        else if (m[4]) out += '<span class="sy-kw">' + esc + '</span>';
        else if (m[5]) out += '<span class="sy-num">' + esc + '</span>';
        lastIdx = tokenRe.lastIndex;
      }
      out += escapeHtml(rawLine.slice(lastIdx));
      return out;
    };

    const updateHighlight = () => {
      const lines = editor.value.split('\n');
      let nums = '';
      let htmlOut = '';
      for (let i = 0; i < lines.length; i++) {
        const ln = i + 1;
        nums += ln + '\n';
        const lineHtml = highlightSingleLine(lines[i]);
        if (ln === errorLineNum) {
          htmlOut += '<span class="err-line">' + (lineHtml || ' ') + '</span>\n';
        } else {
          htmlOut += lineHtml + '\n';
        }
      }
      gutter.textContent = nums;
      hl.innerHTML = htmlOut;
      updateCursorPos();
    };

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
    });
    editor.addEventListener('click', updateCursorPos);
    editor.addEventListener('keyup', updateCursorPos);
    editor.addEventListener('scroll', () => {
      hl.scrollTop = editor.scrollTop;
      hl.scrollLeft = editor.scrollLeft;
      gutter.scrollTop = editor.scrollTop;
    });

    editor.addEventListener('keydown', (e) => {
      if (e.key === 'Tab') {
        e.preventDefault();
        const s = editor.selectionStart;
        editor.value = editor.value.substring(0, s) + '    ' + editor.value.substring(editor.selectionEnd);
        editor.selectionStart = editor.selectionEnd = s + 4;
        updateHighlight();
      } else if (e.key === 'Enter') {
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
      document.getElementById('modal-title').textContent = title;
      document.getElementById('modal-body').textContent = text;
      document.getElementById('modal').style.display = 'flex';
    };

    const closeModal = () => {
      document.getElementById('modal').style.display = 'none';
      if (errorLineNum > 0) jumpToLine(errorLineNum);
      else editor.focus();
    };

    const showDosScreen = () => { dosScreen.style.display = 'flex'; };
    const hideDosScreen = () => { stopSpeaker(); dosScreen.style.display = 'none'; editor.focus(); };

    const loadSample = (key) => {
      errorLineNum = 0;
      editor.value = samples[key];
      updateHighlight();
      msgLog.textContent = 'Loaded demo: ' + key + ' (' + editor.value.split('\n').length + ' lines). Press Alt+R to Run.';
      closeMenus();
    };
    loadSample('FPGA');

    const loadRemoteFile = (fn) => {
      floppySeek();
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('LOADFILE::' + fn);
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
        } else if (msg.startsWith('CMD:')) {
          const c = msg.slice(4);
          if (c === 'CLS') dosOut.textContent = '';
          else if (c === 'INPUT') { dosInRow.style.display = 'flex'; dosStdin.focus(); }
          else if (c === 'RUN') { dosInRow.style.display = 'none'; }
          else if (c === 'DONE') {
            dosInRow.style.display = 'none';
            stopSpeaker();
            dosOut.textContent += '\nC:\\TC\\BIN>';
            msgLog.textContent = 'Execution finished on Shrike-Fi.';
          }
          else if (c.startsWith('SOUND:')) pcSpeaker(parseInt(c.slice(6)));
          else if (c === 'NOSOUND') stopSpeaker();
          else if (c.startsWith('COMPILE_OK:')) {
            errorLineNum = 0;
            updateHighlight();
            tone(880, 0.06, 'square', 0.03);
            const lines = editor.value.split('\n').length;
            const fname = document.getElementById('fname-label').textContent;
            msgLog.textContent = `Compiling ${fname}...\nSuccess: ${lines} lines compiled, 0 warnings, 0 errors.`;
            showModal('Compiling ' + fname,
              `Main file : ${fname}\nLines compiled : ${lines}\nWarnings       : 0\nErrors         : 0\n\n      Success : Press OK`);
          } else if (c.startsWith('COMPILE_ERR:')) {
            tone(220, 0.14, 'sawtooth', 0.04);
            const errTxt = msg.slice(12);
            const m = errTxt.match(/Line (\d+):/);
            errorLineNum = m ? parseInt(m[1]) : 1;
            updateHighlight();
            const fname = document.getElementById('fname-label').textContent;
            msgLog.textContent = `Compiling ${fname}...\nError ${fname} ${errTxt}`;
            showModal('Message Window - Errors', `Error ${fname} ${errTxt}\n\nPress OK to jump to line ${errorLineNum}.`);
          } else if (c.startsWith('FILES:')) {
            const list = c.slice(6).split('|').filter(Boolean);
            let html = list.length ? 'Select a file on LittleFS:\n\n' : 'No saved .CPP files found.\n';
            list.forEach(f => {
              html += `<div style="cursor:pointer; color:#000080; font-weight:bold; padding:2px 0;" onclick="loadRemoteFile('${f}')">&gt; ${f}</div>`;
            });
            document.getElementById('modal-title').textContent = 'Load a File (Alt+O)';
            document.getElementById('modal-body').innerHTML = html;
            document.getElementById('modal').style.display = 'flex';
          } else if (c.startsWith('LOADED:')) {
            errorLineNum = 0;
            const sep = c.indexOf('::');
            const fn = c.slice(7, sep);
            document.getElementById('fname-label').textContent = fn;
            editor.value = c.slice(sep + 2);
            updateHighlight();
            msgLog.textContent = 'Loaded ' + fn + ' from LittleFS.';
            closeModal();
          } else if (c.startsWith('REGS:')) {
            msgLog.textContent = 'FPGA SPI Telemetry:\n' + c.slice(5);
            showModal('ForgeFPGA Registers (0x00 - 0x0F)', c.slice(5));
          }
        }
      };
    };
    connectWS();

    const compileCode = () => {
      closeMenus();
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('COMPILE::' + editor.value);
    };

    const runCode = () => {
      closeMenus();
      showDosScreen();
      dosOut.textContent = 'C:\\TC\\BIN>' + document.getElementById('fname-label').textContent.replace('.CPP', '.EXE') + '\n\n';
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('RUN::' + editor.value);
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
      closeMenus();
      const name = prompt('Save file as (.CPP):', document.getElementById('fname-label').textContent);
      if (name && ws && ws.readyState === WebSocket.OPEN) {
        floppySeek();
        const clean = name.toUpperCase().endsWith('.CPP') ? name.toUpperCase() : name.toUpperCase() + '.CPP';
        document.getElementById('fname-label').textContent = clean;
        ws.send('SAVE::' + clean + '::' + editor.value);
        msgLog.textContent = 'Saved ' + clean + ' to LittleFS flash.';
        showModal('Turbo C++', 'Saved ' + clean + ' to LittleFS.');
      }
    };

    const openFileModal = () => {
      closeMenus();
      floppySeek();
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('LISTFILES::');
    };

    const inspectFpga = () => {
      closeMenus();
      if (ws && ws.readyState === WebSocket.OPEN) ws.send('REGS::');
    };

    const newFile = () => {
      closeMenus();
      errorLineNum = 0;
      document.getElementById('fname-label').textContent = 'NONAME00.CPP';
      editor.value = '#include <stdio.h>\n\nvoid main() {\n    \n}\n';
      updateHighlight();
      msgLog.textContent = 'Created new file NONAME00.CPP.';
    };

    const aboutTC = () => {
      closeMenus();
      showModal('About Turbo C++', 'Borland Turbo C++ Version 3.0\nShrike-Fi Dual-Silicon Edition\nESP32-S3 + Renesas ForgeFPGA\n\nBrowser-Safe Shortcuts:\nAlt+C : Compile   Alt+R : Run\nAlt+U : UserScr   Alt+S / Alt+O : Save/Open\nAlt+L : Line Nos  Alt+F : Fullscreen\nAlt+H : Help      Esc   : Close Dialog / Screen');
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
      sfxOn = !sfxOn;
      document.getElementById('sfx-btn').innerHTML = '<span class="hk">' + (sfxOn ? 'SFX:ON' : 'SFX:OFF') + '</span>';
      if (sfxOn) tone(880, 0.04);
    };

    const toggleFullscreen = () => {
      closeMenus();
      const docEl = document.documentElement;
      if (!document.fullscreenElement) {
        if (docEl.requestFullscreen) docEl.requestFullscreen().catch(()=>{});
      } else {
        if (document.exitFullscreen) document.exitFullscreen().catch(()=>{});
      }
    };

    document.addEventListener('keydown', (e) => {
      if (e.key === 'Escape') {
        if (dosScreen.style.display === 'flex') hideDosScreen();
        else closeModal();
        return;
      }
      if (!e.altKey) return;
      const k = e.key.toLowerCase();
      if (k === 'c') { e.preventDefault(); compileCode(); }
      else if (k === 'r') { e.preventDefault(); runCode(); }
      else if (k === 'u') { e.preventDefault(); showDosScreen(); }
      else if (k === 's') { e.preventDefault(); saveFilePrompt(); }
      else if (k === 'o') { e.preventDefault(); openFileModal(); }
      else if (k === 'n') { e.preventDefault(); newFile(); }
      else if (k === 'l') { e.preventDefault(); toggleLines(); }
      else if (k === 'g') { e.preventDefault(); inspectFpga(); }
      else if (k === 'h') { e.preventDefault(); aboutTC(); }
      else if (k === 'f') { e.preventDefault(); toggleFullscreen(); }
    });
  </script>
</body>
</html>
)rawliteral";

// --- WebSocket Protocol Handler ---
void onWsEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type != WS_EVT_DATA) return;
  String msg = "";
  for (size_t i = 0; i < len; i++) msg += (char)data[i];

  if (msg.startsWith("BREAK::")) {
    breakFlag = true;
    waitingForScanf = false;
  } else if (msg.startsWith("STDIN::")) {
    scanfValue = msg.substring(7).toInt();
    waitingForScanf = false;
  } else if (msg.startsWith("COMPILE::")) {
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
  } else if (msg.startsWith("LISTFILES::")) {
    String list = "";
    File root = LittleFS.open("/");
    File f = root.openNextFile();
    while (f) {
      String fn = String(f.name());
      if (fn.endsWith(".CPP")) list += fn + "|";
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
  }

  fpga.begin();
  fpga.flash("/bitstream.bin", shrike_picorv32_bin_len);
  delay(100);

  WiFi.softAP(AP_SSID, AP_PASS);

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send_P(200, "text/html", index_html);
  });
  server.begin();
}

void loop() {
  ws.cleanupClients();
  if (runRequested) {
    runRequested = false;
    isRunning = true;
    breakFlag = false;
    cEngine.run(sourceCode);
    isRunning = false;
    waitingForScanf = false;
    dosCmd("DONE");
  }
}
        
