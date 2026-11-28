#ifndef EARendil_NMEA_GNSS_H
#define EARendil_NMEA_GNSS_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>

// Small allocation-free NMEA 0183 parser shared by the ESP32 sketch and host tests.
struct GnssFix {
    bool valid;
    double latitude;
    double longitude;
    float altitude_m;
    float hdop;
    uint8_t quality;
    uint8_t satellites;
    uint32_t epoch_ms;
    uint32_t received_ms;
    uint32_t sequence;
};

class NmeaGnss {
public:
    NmeaGnss() : _length(0), _fix{false,0,0,0,0,0,0,0,0,0}, _epochKnown(false), _lastEpoch(0) {}

    void feed(char c, uint32_t now) {
        if (c == '\n') {
            _line[_length] = '\0';
            parse(_line, now);
            _length = 0;
        } else if (c != '\r') {
            if (_length + 1 < sizeof(_line)) _line[_length++] = c;
            else _length = 0;
        }
    }

    const GnssFix& fix() const { return _fix; }
    bool fresh(uint32_t now, uint32_t maxAgeMs) const {
        return _fix.valid && (uint32_t)(now - _fix.received_ms) <= maxAgeMs;
    }

private:
    char _line[128];
    size_t _length;
    GnssFix _fix;
    bool _epochKnown;
    uint32_t _lastEpoch;

    static bool number(const char *s, double &v) {
        if (!s || !*s) return false;
        char *end = 0;
        v = strtod(s, &end);
        return end != s && *end == '\0' && isfinite(v);
    }
    static bool timeOfDay(const char *s, uint32_t &ms) {
        if (!s || strlen(s) < 6) return false;
        for (int i=0; i<6; ++i) if (s[i] < '0' || s[i] > '9') return false;
        int h=(s[0]-'0')*10+s[1]-'0', m=(s[2]-'0')*10+s[3]-'0', sec=(s[4]-'0')*10+s[5]-'0';
        if (h>23 || m>59 || sec>60) return false;
        int fraction=0, scale=100;
        if (s[6] == '.') {
            if (!s[7]) return false;
            for (size_t i=7; s[i]; ++i) {
                if (s[i]<'0' || s[i]>'9') return false;
                if (scale) { fraction += (s[i]-'0')*scale; scale/=10; }
            }
        } else if (s[6] != '\0') return false;
        ms=((uint32_t)h*3600u+(uint32_t)m*60u+(uint32_t)sec)*1000u+(uint32_t)fraction;
        return true;
    }
    static bool coordinate(const char *value, const char *hem, bool latitude, double &degrees) {
        double raw;
        if (!number(value, raw) || raw < 0.0 || !hem || hem[1] != '\0') return false;
        double whole=floor(raw/100.0), minutes=raw-whole*100.0;
        double limit=latitude ? 90.0 : 180.0;
        if (minutes < 0.0 || minutes >= 60.0 || whole > limit || (whole == limit && minutes != 0.0)) return false;
        char h=hem[0];
        if (latitude ? (h!='N' && h!='S') : (h!='E' && h!='W')) return false;
        degrees=whole+minutes/60.0;
        if (h=='S' || h=='W') degrees=-degrees;
        return true;
    }
    static int split(char *s, char *fields[], int capacity) {
        int n=0;
        if (!capacity) return 0;
        fields[n++]=s;
        while (*s && n<capacity) if (*s++==',') { s[-1]='\0'; fields[n++]=s; }
        return n;
    }
    void parse(char *line, uint32_t now) {
        if (line[0] != '$') return;
        char *star=strchr(line, '*');
        if (!star || !star[1] || !star[2] || star[3] || !isxdigit((unsigned char)star[1]) || !isxdigit((unsigned char)star[2])) return;
        uint8_t sum=0;
        for (char *p=line+1; p<star; ++p) sum^=(uint8_t)*p;
        char *end=0; long expected=strtol(star+1,&end,16);
        if (end != star+3 || *end || expected<0 || expected>255 || sum!=(uint8_t)expected) return;
        *star='\0';
        char *f[20]; int n=split(line+1,f,20);
        if (!n || strlen(f[0])<3) return;
        const char *kind=f[0]+strlen(f[0])-3;
        if (strcmp(kind,"GGA")==0 && n>=11) parseGga(f,n,now);
        else if (strcmp(kind,"RMC")==0 && n>=10) parseRmc(f,n,now);
    }
    bool epoch(const char *s, uint32_t &value) { return timeOfDay(s,value); }
    void newEpoch(uint32_t value, uint32_t now) {
        if (!_epochKnown || value != _lastEpoch) {
            ++_fix.sequence;
            _lastEpoch=value; _epochKnown=true;
            _fix.received_ms=now;
        }
        _fix.epoch_ms=value;
    }
    void parseGga(char **f, int, uint32_t now) {
        double q,sats,hdop,alt,lat,lon; uint32_t e;
        if (!epoch(f[1],e) || !number(f[6],q) || q<0 || q>8 || floor(q)!=q) return;
        if (q==0) { _fix.valid=false; _fix.quality=0; return; }
        if (!number(f[7],sats) || !number(f[8],hdop) || !number(f[9],alt)) return;
        if (sats<0 || sats>255 || floor(sats)!=sats || hdop<0 || !isfinite(alt)) return;
        if (!coordinate(f[2],f[3],true,lat) || !coordinate(f[4],f[5],false,lon)) return;
        newEpoch(e,now);
        _fix.valid=true; _fix.latitude=lat; _fix.longitude=lon; _fix.altitude_m=(float)alt;
        _fix.hdop=(float)hdop; _fix.quality=(uint8_t)q; _fix.satellites=(uint8_t)sats;
    }
    void parseRmc(char **f, int, uint32_t now) {
        uint32_t e; double lat,lon;
        if (!epoch(f[1],e)) return;
        if (f[2][0]=='V' && f[2][1]=='\0') { _fix.valid=false; _fix.quality=0; return; }
        if (!(f[2][0]=='A' && f[2][1]=='\0') || !coordinate(f[3],f[4],true,lat) || !coordinate(f[5],f[6],false,lon)) return;
        // RMC can establish liveness/position but has no fix quality: require an existing GGA quality.
        if (_fix.quality==0) return;
        newEpoch(e,now); _fix.latitude=lat; _fix.longitude=lon; _fix.valid=true;
    }
};

#endif
