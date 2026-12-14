"""Exercise firmware request construction and RTCM decoding with a fake caster."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / 'src/functions/gnss/Rover_NTRIP.cpp').read_text()
code = r'''
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
struct String : std::string {
    using std::string::string;
    String(const std::string &s):std::string(s){}
    String(uint16_t i):std::string(std::to_string(i)){}
    bool isEmpty() const {return empty();}
    bool startsWith(const char *s) const {return find(s)==0;}
    int indexOf(const char *s) const {return int(find(s));}
    int indexOf(char c) const {return int(find(c));}
    String substring(int i,int n) const {return substr(i,n);}
    void trim(){if(!empty() && back()=='\r') pop_back();}
    void toLowerCase(){for(auto &c:*this)c=tolower(c);}
};
struct Client {
    String input, request, output;
    void stop(){}
    void setTimeout(int){}
    bool connect(const char*,int){return true;}
    bool connected(){return true;}
    String mirrored;
    void enqueueNmea(const uint8_t *buf, size_t n){
        mirrored.append((const char*)buf,n);
    }
    size_t print(String s){request=s;return s.size();}
    int available(){return input.size();}
    String readStringUntil(char c){
        auto i=input.find(c);
        if(i==String::npos)return "";
        String line=input.substr(0,i);input.erase(0,i+1);return line;
    }
    int read(uint8_t *buf,size_t n){memcpy(buf,input.data(),n);input.erase(0,n);return n;}
    size_t write(const uint8_t *buf,size_t n){output.append((const char*)buf,n);return n;}
} io, Serial1;
Client &client(){return io;}
Client &wifiClient(){return io;}
Client &gsmClient(){return io;}
Client &backendAgent(){return io;}
bool usesDataBroker(){return false;}
bool loadConfiguration(){return true;}
bool isWifiConnection(){return true;}
void sendGga(){}
void delay(int){}
uint32_t millis(){static uint32_t t=0;return ++t;}
String base64(String){return "test";}
'''
header = (root / 'include/functions/gnss/Rover_NTRIP.h').read_text()
code += header[header.index('struct NtripCasterConfig'):header.index('bool configureRoverNtrip')]
code += src[src.index('    struct Session'):src.index('    WiFiClient &wifiClient')]
code += src[src.index('    void disconnect('):src.index('    void sendGga()')]
code += src[src.index('void loopRoverNtrip()'):src.index('RoverNtripStatus roverNtripStatus()')]
code += r'''
int main(){
    auto &s=session();
    s.settings.caster.host="caster.example";s.settings.caster.mountpoint="M";
    io.input="ICY 200 OK\r\nabc";
    assert(openStream()&&io.request.startsWith("GET /M HTTP/1.0\r\n"));
    loopRoverNtrip();assert(Serial1.output=="abc");
    assert(io.mirrored=="abc");
    s.settings.caster.version="2.0";s.settings.caster.username="u";
    io.input="HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n3\r\nxyz\r\n2;ext\r\n12\r\n0\r\n";
    assert(openStream()&&io.request.startsWith("GET /M HTTP/1.1\r\nHost: caster.example:2101\r\nNtrip-Version: Ntrip/2.0\r\n"));
    assert(io.request.indexOf("Authorization: Basic test")>0);
    for(int i=0;i<10&&s.connected;i++)loopRoverNtrip();
    assert(!s.connected&&Serial1.output=="abcxyz12");
    assert(io.mirrored=="abcxyz12");
    io.input="ICY 200 OK\r\n";
    io.input.append("\xd3\x00\xff",3);
    assert(openStream());loopRoverNtrip();
    assert(io.mirrored==Serial1.output && io.mirrored.size()==11);
    io.input="HTTP/1.1 401 Unauthorized\r\n";assert(!openStream());
    io.input="SOURCETABLE 200 OK\r\n";assert(!openStream());
}
'''
with tempfile.TemporaryDirectory() as directory:
    exe = Path(directory) / 'test'
    subprocess.run(['c++','-std=c++17','-x','c++','-','-o',str(exe)], input=code, text=True, check=True)
    subprocess.run([str(exe)],check=True)
print('PASS: NTRIP 1.0, 2.0, chunked RTCM and rejected connections')
