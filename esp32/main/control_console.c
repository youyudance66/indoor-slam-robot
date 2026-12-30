#include "control_console.h"
#include <string.h>
ConsoleAction ControlConsole_Byte(ControlConsole *c,uint8_t b,uint32_t *value){
    if(b==3){c->used=0;c->invalid=false;return CONSOLE_STOP;}
    if(b=='\r')return CONSOLE_NONE;
    if(b!='\n'){
        if(b<32 || b>126 || c->used>=sizeof(c->line)-1)c->invalid=true;
        else c->line[c->used++]=(char)b;
        return CONSOLE_NONE;
    }
    c->line[c->used]=0;ConsoleAction action=CONSOLE_INVALID;
    if(!c->invalid){
        if(!strcmp(c->line,"STOP") || !strcmp(c->line,"DISARM"))action=CONSOLE_STOP;
        else if(c->used==12 && !memcmp(c->line,"ARM ",4)){
            uint32_t token=0;bool valid=true;
            for(size_t i=4;i<12;i++){
                unsigned char ch=(unsigned char)c->line[i];unsigned digit;
                if(ch>='0' && ch<='9')digit=ch-'0';
                else if(ch>='a' && ch<='f')digit=ch-'a'+10;
                else if(ch>='A' && ch<='F')digit=ch-'A'+10;
                else{valid=false;break;}
                token=token*16+digit;
            }
            if(valid && token){*value=token;action=CONSOLE_ARM;}
        }else if(!c->used)action=CONSOLE_NONE;
    }
    c->used=0;c->invalid=false;return action;
}
