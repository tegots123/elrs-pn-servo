-- PN Servo: program a PN Racing servo through the ELRS receiver (pn-servo firmware)
-- Copy to /SCRIPTS/TOOLS/ on the radio SD card. Run it from SYS -> Tools.
--
-- Everything is fetched in one request from the receiver's hidden "PN Raw" field,
-- so the screen fills at once instead of field by field.
-- On receivers that cannot hear the servo (e.g. ER3C-i) the values are the last ones
-- written, and Write ends with "Sent (not verified)".

local RX = 0xEC        -- CRSF address of the receiver
local ME = 0xEF        -- handset address (same as elrsV3.lua)
local HW_FIELDS = 36   -- the Hobbywing ESC folder registered right after "PN Raw"
local RAW = 21         -- "PN Raw" = PN folder + 21 (output, prog, read, 16 settings, write, raw)

local function list(...) return { ... } end

-- Same order as the firmware (PnServo::Setting). Either a list of labels, or a number
-- with min/max and a display format. Neutral is signed (sent as int8).
local S = {
  { "Servo Angle", nil, 0, 255, "%d deg" },
  { "Neutral", nil, -128, 127, "%d" },
  { "PWM Power", nil, 0, 100, "%d%%" },
  { "Damping", nil, 0, 255, "%d" },
  { "Sensitivity", list("Ultra High", "High", "Medium", "Low") },
  { "Input Mode", list("Normal", "Futaba SR", "Sanwa SSR") },
  { "Inversion", list("Off", "On") },
  { "Soft Start", list("Off", "On") },
  { "Signal Lost", list("Release", "Keep Pos", "Neutral") },
  { "Overload Prot", list("Off", "On") },
  { "OL1 Time", nil, 0, 250, "t" },
  { "OL1 Power", nil, 0, 100, "%d%%" },
  { "OL2 Time", nil, 0, 250, "t" },
  { "OL2 Power", nil, 0, 100, "%d%%" },
  { "OL3 Time", nil, 0, 250, "t" },
  { "OL3 Power", nil, 0, 100, "%d%%" },
}
local NEUTRAL = 2

-- Rows on screen: 1 = Servo Output, 2 = Program/Exit, 3 = Read, 4..19 = settings, 20 = Write
local ROW_OUT, ROW_PROG, ROW_READ, ROW_FIRST = 1, 2, 3, 4
local ROW_WRITE = #S + 4

local base            -- field id of the "PN Servo" folder
local outOptions = { "Off" }
local val = {}        -- value per setting (as shown, Neutral signed)
local pnState, valid, dirty, output, message, prog = 0, false, false, 0, "", false
local lastField, lastName = 0, ""
local step = "ping"   -- ping, check, options, ready
local pending         -- field id we're waiting for
local chunk, buf = 0, {}
local sentAt, nextPoll = 0, 0
local polling = false -- poll the raw field while a job runs
local sel, top, editing, editVal, confirm = 1, 1, false, 0, false

local function fieldId(row)
  if row == ROW_OUT then return base + 1 end
  if row == ROW_PROG then return base + 2 end
  if row == ROW_READ then return base + 3 end
  if row == ROW_WRITE then return base + 20 end
  return base + 4 + (row - ROW_FIRST)
end

local function request(id, c)
  pending, chunk = id, c or 0
  if chunk == 0 then buf = {} end
  crossfireTelemetryPush(0x2C, { RX, ME, id, chunk })
  sentAt = getTime()
end

local function write(id, value)
  crossfireTelemetryPush(0x2D, { RX, ME, id, value })
end

local function cstring(t, i)
  local s = ""
  while t[i] and t[i] ~= 0 do s = s .. string.char(t[i]); i = i + 1 end
  return s, i + 1
end

local function shown(i, v)
  local s = S[i]
  if s[2] then return s[2][v + 1] or "?" end
  if s[5] == "t" then return string.format("%d.%ds", math.floor(v / 10), v % 10) end
  return string.format(s[5], v)
end

local function minVal(i) return S[i][2] and 0 or S[i][3] end
local function maxVal(i) return S[i][2] and #S[i][2] - 1 or S[i][4] end

-- A whole field arrived (all chunks); t = parent, type, name, data...
local function onField(id, t)
  local name, i = cstring(t, 3)
  if id == lastField then lastName = name end
  if step == "check" then
    if name == "PN Raw" then
      base = id - RAW
      step = "options"
    elseif id > 1 and lastField - id < 70 then
      request(id - 1) -- search backwards for it
      return
    else
      message, step = "No PN servo support (last: " .. lastName .. " #" .. lastField .. ")", "error"
      return
    end
  end
  if id == base + RAW then
    local v = cstring(t, i)
    pnState = string.byte(v, 1) - 48
    valid = string.byte(v, 2) == 49
    dirty = string.byte(v, 3) == 49
    output = string.byte(v, 4) - 48
    prog = string.byte(v, 5) == 49
    for k = 1, #S do
      local h = tonumber(string.sub(v, 4 + 2 * k, 5 + 2 * k), 16) or 0
      val[k] = (k == NEUTRAL) and h - 128 or h
    end
    message = string.sub(v, 6 + 2 * #S)
    polling = pnState == 1
    if step == "options" then request(base + 1) end
  elseif id == base + 1 then
    local opts = cstring(t, i)
    outOptions = {}
    for o in string.gmatch(opts, "[^;]+") do outOptions[#outOptions + 1] = o end
    step = "ready"
  end
end

local function receive()
  while true do
    local cmd, d = crossfireTelemetryPop()
    if cmd == nil then return end
    if cmd == 0x29 and d[2] == RX and step == "ping" then
      local _, i = cstring(d, 3)
      local count = d[i + 12]
      lastField = count
      step = "check"
      request(count - HW_FIELDS) -- "PN Raw" sits right before the Hobbywing ESC folder
    elseif cmd == 0x2B and d[2] == RX and d[3] == pending then
      for k = 5, #d do buf[#buf + 1] = d[k] end -- chunk data (the first starts with parent, type)
      if d[4] > 0 then
        request(pending, chunk + 1)
      else
        local id = pending
        pending = nil
        onField(id, buf)
      end
    end
  end
end

local function poll()
  local now = getTime()
  if step == "ping" then
    if now > sentAt + 100 then
      crossfireTelemetryPush(0x28, { 0x00, 0xEA })
      sentAt = now
    end
    return
  end
  if pending then
    if now > sentAt + 80 then request(pending, chunk) end -- retry
    return
  end
  if step == "ready" and now > nextPoll then
    nextPoll = now + (polling and 30 or 100) -- keep the screen live
    request(base + RAW)
  end
end

local function refreshSoon()
  polling = true
  nextPoll = getTime() + 30
end

local function startEdit()
  if sel == ROW_PROG then
    write(fieldId(ROW_PROG), 1)
    message = prog and "Exiting..." or "Requesting..."
    refreshSoon()
  elseif sel == ROW_READ then
    if not prog then message = "Program Mode first"; return end
    write(fieldId(ROW_READ), 1)
    pnState, message = 1, "Reading..."
    refreshSoon()
  elseif sel == ROW_WRITE then
    if not prog then message = "Program Mode first"; return end
    if valid then confirm = true end
  elseif sel == ROW_OUT then
    editing, editVal = true, output
  elseif valid then
    editing, editVal = true, val[sel - ROW_FIRST + 1]
  end
end

local function commitEdit()
  editing = false
  if sel == ROW_OUT then
    if editVal ~= output then
      output = editVal
      write(fieldId(ROW_OUT), editVal)
      message = "RX reconnecting..."
      refreshSoon()
      nextPoll = getTime() + 300
    end
    return
  end
  local i = sel - ROW_FIRST + 1
  if editVal ~= val[i] then
    val[i] = editVal
    write(fieldId(sel), editVal % 256) -- Neutral: int8 as a byte (two's complement)
    dirty = true
  end
end

local function adjust(dir, fast)
  local lo, hi
  if sel == ROW_OUT then lo, hi = 0, #outOptions - 1
  else local i = sel - ROW_FIRST + 1; lo, hi = minVal(i), maxVal(i) end
  editVal = editVal + dir * (fast and 10 or 1)
  if editVal < lo then editVal = lo end
  if editVal > hi then editVal = hi end
end

local function rowText(row)
  if row == ROW_OUT then
    local v = editing and sel == ROW_OUT and editVal or output
    return "Servo Output", outOptions[v + 1] or "?"
  elseif row == ROW_PROG then
    return prog and "[Exit Prog Mode]" or "[Program Mode]", ""
  elseif row == ROW_READ then
    return "[Read Servo]", ""
  elseif row == ROW_WRITE then
    return dirty and "[Write to Servo] *" or "[Write to Servo]", ""
  end
  local i = row - ROW_FIRST + 1
  if not valid then return S[i][1], "--" end
  local v = (editing and sel == row) and editVal or val[i]
  return S[i][1], shown(i, v)
end

local function draw()
  lcd.clear()
  local lines = math.floor(LCD_H / 8) - 2
  lcd.drawText(1, 0, "PN Racing Servo", INVERS)
  if step ~= "ready" then
    local txt = ({ ping = "Waiting for RX...", check = "Checking RX...", options = "Loading..." })[step] or message
    lcd.drawText(1, 20, txt, SMLSIZE)
    return
  end
  if confirm then
    lcd.drawText(2, 16, "Write to servo?", 0)
    lcd.drawText(2, 32, "ENTER = yes  EXIT = no", SMLSIZE)
    return
  end
  if sel < top then top = sel end
  if sel >= top + lines then top = sel - lines + 1 end
  for k = 0, lines - 1 do
    local row = top + k
    if row > ROW_WRITE then break end
    local y = 9 + k * 8
    local label, value = rowText(row)
    local flags = SMLSIZE
    if row == sel and not editing then flags = flags + INVERS end
    lcd.drawText(1, y, label, flags)
    local vflags = SMLSIZE
    if row == sel and editing then vflags = vflags + INVERS + BLINK end
    lcd.drawText(LCD_W - 1, y, value, vflags + RIGHT)
  end
  local status = message
  if status == "" then
    status = prog and "" or "Program Mode, then power-cycle"
  end
  lcd.drawText(1, LCD_H - 7, status, SMLSIZE)
end

local function run(event)
  receive()
  poll()
  if confirm then
    if event == EVT_VIRTUAL_ENTER then
      write(fieldId(ROW_WRITE), 4) -- confirmed
      pnState, message = 1, "Writing..."
      confirm = false
      refreshSoon()
    elseif event == EVT_VIRTUAL_EXIT then
      confirm = false
    end
  elseif editing then
    if event == EVT_VIRTUAL_NEXT then adjust(1)
    elseif event == EVT_VIRTUAL_PREV then adjust(-1)
    elseif event == EVT_VIRTUAL_NEXT_REPT then adjust(1, true)
    elseif event == EVT_VIRTUAL_PREV_REPT then adjust(-1, true)
    elseif event == EVT_VIRTUAL_ENTER then commitEdit()
    elseif event == EVT_VIRTUAL_EXIT then editing = false end
  else
    if event == EVT_VIRTUAL_NEXT then sel = math.min(sel + 1, ROW_WRITE)
    elseif event == EVT_VIRTUAL_PREV then sel = math.max(sel - 1, 1)
    elseif event == EVT_VIRTUAL_ENTER and step == "ready" and pnState ~= 1 then startEdit()
    elseif event == EVT_VIRTUAL_EXIT then return 1 end
  end
  draw()
  return 0
end

local function init()
  sentAt = 0
end

return { init = init, run = run }
