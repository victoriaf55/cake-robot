"""Exercise the serial protocol and firmware state machine without hardware."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/cake_moveit'))
from cake_moveit.scripts.icing import SerialIcing


class Transport:
    def __init__(self):
        self.commands = []
        self.reply = None
        self.closed = False

    def write(self, data):
        self.commands.append(data.decode().strip())

    def readline(self):
        if self.reply is not None:
            return self.reply
        return ('ACK ' + self.commands[-1] + '\n').encode()

    def close(self):
        self.closed = True


class IcingTest(unittest.TestCase):
    def test_acknowledged_start_stop(self):
        transport = Transport()
        motor = SerialIcing(transport)
        self.assertTrue(motor.set_enabled(True))
        self.assertTrue(motor.set_enabled(False))
        self.assertEqual(transport.commands, ['ON', 'OFF'])

    def test_configurable_plunger_rate(self):
        transport = Transport()
        motor = SerialIcing(transport)
        self.assertTrue(motor.set_rate(0.25))
        self.assertEqual(transport.commands, ['RATE 0.250'])
        for value in (0.0, 5.1):
            with self.assertRaises(ValueError):
                motor.set_rate(value)

    def test_timeout_and_fault_latch_allow_stop(self):
        for reply in (b'', b'ERR LIMIT\n', b'ACK PING\n'):
            transport = Transport()
            transport.reply = reply
            motor = SerialIcing(transport)
            self.assertFalse(motor.set_enabled(True))
            self.assertIsNotNone(motor.error)
            self.assertFalse(motor.set_enabled(True))
            self.assertEqual(transport.commands, ['ON'])
            transport.reply = None
            self.assertTrue(motor.set_enabled(False))
            self.assertIsNotNone(motor.error)
            motor.close()
            self.assertTrue(transport.closed)
            self.assertEqual(transport.commands[-1], 'OFF')

    def test_heartbeat_failure_attempts_stop(self):
        transport = Transport()
        transport.reply = b'ERR WATCHDOG\n'
        motor = SerialIcing(transport)
        motor._heartbeat()
        self.assertEqual(transport.commands, ['PING', 'OFF'])
        self.assertIsNotNone(motor.error)

    @unittest.skipUnless(shutil.which('c++'), 'C++ compiler unavailable')
    def test_firmware_state_machine(self):
        firmware = ROOT / 'ros2_ws/src/cake_moveit/firmware/icing_stepper/icing_stepper.ino'
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            (folder / 'Arduino.h').write_text('''
#include <string>
#include <cstdint>
#include <cstdlib>
using byte = unsigned char;
const int LOW=0, HIGH=1, OUTPUT=1;
unsigned long clockUs=0;
int pulses=0;
void pinMode(int, int) {}
void digitalWrite(int pin, int value) { if(pin==2 && value==HIGH) ++pulses; }
void delayMicroseconds(int n) { clockUs += n; }
unsigned long micros() { return clockUs; }
unsigned long millis() { return clockUs/1000; }
struct SerialMock {
  std::string input, output;
  void begin(int) {}
  int available() { return input.size(); }
  char read() { char c=input[0]; input.erase(0,1); return c; }
  void print(const char* s) { output += s; }
  void println(const char* s) { output += std::string(s)+"\\n"; }
} Serial;
''')
            source = '#include "' + str(firmware) + '"\n' + '''
#include <cassert>
void send(const char* s) { Serial.input=s; loop(); }
int main() {
  setup(); loop(); assert(pulses==0 && !dispensing);
  send("HELLO\\n"); assert(!dispensing);
  send("RATE 0.500\\n");
  assert(periodUs==(unsigned long)(1000000.0/(0.5*STEPS_PER_MM)));
  send("ON\\n"); assert(dispensing);
  clockUs+=periodUs; loop(); assert(pulses==1);
  send("OFF\\n"); clockUs+=10000; loop(); assert(pulses==1);
  send("ON\\n"); clockUs+=WATCHDOG_MS*1000; loop();
  assert(!dispensing && !strcmp(fault,"WATCHDOG"));
  send("ON\\n"); assert(!dispensing);
  send("OFF\\n"); assert(!dispensing);
  fault=nullptr; steps=MAX_STEPS-1;
  send("ON\\n"); clockUs+=periodUs; loop();
  assert(!dispensing && steps==MAX_STEPS && !strcmp(fault,"LIMIT"));
  send("HELLO\\n"); send("ON\\n"); assert(!dispensing);
  fault=nullptr; steps=0; send("ON\\n"); send("invalid\\n");
  assert(!dispensing && !strcmp(fault,"COMMAND"));
}
'''
            (folder / 'test.cpp').write_text(source)
            subprocess.run(['c++', '-std=c++11', '-I', str(folder),
                            str(folder / 'test.cpp'), '-o', str(folder / 'test')], check=True)
            subprocess.run([str(folder / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
