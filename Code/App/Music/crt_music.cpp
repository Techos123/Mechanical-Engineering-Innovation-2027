#include "crt_music.h"
#include "brd_buzzer.h"
#include "sys_delay.h"

namespace
{
constexpr float Startup_Loudness = 0.5f;
}

Class_Music Chariot_Music;

void Class_Music::Play_Note(const float &__Frequency, uint32_t __Duration_Ms)
{
  Brd_Buzzer.Set_Sound(__Frequency, Startup_Loudness);

  Delay_ms(__Duration_Ms);
}

void Class_Music::Play_Startup()
{
  Brd_Buzzer.Init(4000.0f, 0.0f);

  // Sequence copied from StandardRobotpp/application/music/music_start.c.
  Play_Note(0.0f, 2U);
  Play_Note(BUZZER_FREQUENCY_C4, 200U);
  Play_Note(0.0f, 3U);
  Play_Note(BUZZER_FREQUENCY_E5, 200U);
  Play_Note(0.0f, 3U);
  Play_Note(BUZZER_FREQUENCY_G6, 200U);
  Play_Note(0.0f, 15U);
  Play_Note(BUZZER_FREQUENCY_C6, 500U);

  Brd_Buzzer.Set_Sound(0.0f, 0.0f);
}
