-- Gazebo akım bilgisi vermediği için bataryayı motor PWM'inden modeller (BATT_MONITOR=29).
local TAM_AKIM = 50.0   -- tam gazda toplam akım (A)
local function guncelle()
  local top, n = 0.0, 0
  for f = 33, 36 do
    local pwm = SRV_Channels:get_output_pwm(f)
    if pwm then
      top = top + math.max(0.0, math.min(1.0, (pwm - 1000) / 1000.0))
      n = n + 1
    end
  end
  local gaz = 0.0
  if n > 0 then gaz = top / n end
  local s = BattMonitorScript_State()
  s:healthy(true)
  s:current_amps(0.4 + TAM_AKIM * gaz)
  s:voltage(12.6 - 0.7 * gaz)
  s:cell_count(0)
  battery:handle_scripting(0, s)
  return guncelle, 100
end
return guncelle, 500
