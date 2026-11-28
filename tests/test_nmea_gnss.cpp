#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../arduino_ide/esp32_rover_serial_sensors/nmea_gnss.h"

static void send(NmeaGnss &p, const char *s, uint32_t t) { while (*s) p.feed(*s++,t); }
static void sentence(char *out, const char *body) {
    unsigned char sum=0; for (const char *q=body; *q; ++q) sum^=(unsigned char)*q;
    sprintf(out,"$%s*%02X\r\n",body,sum);
}

int main() {
    NmeaGnss p;
    char line[160]; sentence(line,"GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"); send(p,line,100);
    assert(p.fix().valid && p.fix().quality==1 && p.fix().satellites==8);
    assert(p.fix().latitude>48.1172 && p.fix().latitude<48.1174);
    assert(p.fix().longitude>11.5166 && p.fix().longitude<11.5168);
    assert(p.fix().altitude_m>545.3f && p.fix().altitude_m<545.5f);
    assert(p.fresh(1600,1500) && !p.fresh(1601,1500));
    uint32_t seq=p.fix().sequence;
    send(p,line,400); assert(p.fix().sequence==seq); // retransmitted same GNSS epoch
    assert(!p.fresh(1701,1500)); // duplicate packet does not refresh fix age

    sentence(line,"GPGGA,123520,3450.000,S,05822.000,W,1,06,1.1,10.0,M,0.0,M,,"); send(p,line,500);
    assert(p.fix().sequence==seq+1 && p.fix().latitude<0 && p.fix().longitude<0);

    sentence(line,"GPGGA,123521,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,");
    char *checksum=strchr(line,'*'); checksum[1]=(checksum[1]=='0')?'1':'0'; send(p,line,600); assert(p.fix().valid);
    sentence(line,"GPGGA,123521,-1.000,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"); send(p,line,610);
    assert(p.fix().valid && p.fix().latitude<0); // invalid coordinate cannot replace the previous fix
    sentence(line,"GPGGA,123521X,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"); send(p,line,620);
    assert(p.fix().sequence==seq+1);
    sentence(line,"GPGGA,123521.12x,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"); send(p,line,630);
    assert(p.fix().sequence==seq+1);
    sentence(line,"GPRMC,123522,V,,,,,,,230394,,,N");
    send(p,line,700); assert(!p.fix().valid);
    sentence(line,"GPGGA,123523,,,,,0,,,,,,,,"); send(p,line,800); assert(!p.fix().valid && p.fix().quality==0);

    NmeaGnss rollover;
    sentence(line,"GPGGA,235959.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"); send(rollover,line,10);
    sentence(line,"GPGGA,000000.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"); send(rollover,line,20);
    assert(rollover.fix().sequence==2);
    puts("NMEA GNSS tests passed");
}
