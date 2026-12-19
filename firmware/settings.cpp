#include <Arduino.h>
#include <Preferences.h>
#include "common.h"


Preferences preferences;

void loadSettings(){
    preferences.begin("uni-motor", false);
    if(preferences.isKey("settings") && preferences.getBytesLength("settings") == sizeof(Settings)){
        preferences.getBytes("settings", &current_settings, sizeof(Settings));
    }else{
        preferences.putBytes("settings", &current_settings, sizeof(Settings));
    }
    preferences.end();
}

void updateSettings(){
    preferences.begin("uni-motor", false);
    preferences.putBytes("settings", &current_settings, sizeof(Settings));
    preferences.end();
}