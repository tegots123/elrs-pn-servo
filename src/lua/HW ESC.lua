-- HW ESC: program a Hobbywing ESC through the ELRS receiver (hobbywing-esc firmware)
-- Copy to /SCRIPTS/TOOLS/ on the radio SD card. Run it from SYS -> Tools.
--
-- Everything is fetched in one request from the receiver's hidden "ESC Raw" field,
-- so the screen fills at once instead of field by field.

local RX = 0xEC        -- CRSF address of the receiver
local ME = 0xEF        -- handset address (same as elrsV3.lua)
local FIELDS_IN_FOLDER = 36 -- folder, output, prog, read, 26 settings, write, defaults, save/load backup, last reset, raw

local function list(...) return { ... } end
local function range(from, to, step, fmt)
  local t = {}
  for v = from, to, step do t[#t + 1] = string.format(fmt, v) end
  return t
end

local CUTOFF = { "Off", "Auto 3.3V/c" }
for i = 0, 34 do CUTOFF[#CUTOFF + 1] = string.format("%.1fV", 4.0 + i / 10) end
local TURBO_RATE = range(3, 30, 3, "%d/.1s")
TURBO_RATE[#TURBO_RATE + 1] = "Instant"

-- Same order as the firmware (HwEsc::Setting). Either a list of labels, or a number
-- with: min/max as shown on the radio, shift = shown - raw, fmt for display.
local S = {
  { "Running Mode", list("Fwd/Br", "Fwd/Rev/Br", "Fwd/Rev") },
  { "Max Forward", list("30%","32%","34%","36%","38%","40%","42%","44%","46%","48%","50%","53%","56%","59%","62%","65%","68%","71%","74%","77%","80%","85%","90%","95%","100%") },
  { "Max Reverse", list("25%", "50%", "75%", "100%") },
  { "Cutoff", CUTOFF },
  { "Thermal Prot", list("Off", "105C", "125C") },
  { "BEC Voltage", list("6.0V", "7.4V") },
  { "Rotation", list("CCW", "CW") },
  { "Throttle Rate", nil, 1, 30, 0, "%d" },
  { "Neutral Range", nil, 3, 10, 3, "%d%%" },
  { "Initial Force", nil, 1, 15, 1, "%d%%" },
  { "Coast", nil, 0, 15, 0, "%d%%" },
  { "Drive Freq", list("1K", "2K", "4K", "8K", "12K", "16K", "24K", "32K", "Custom") },
  { "Soften Value", nil, 0, 30, 0, "%d deg" },
  { "Soften Range", list("0%","10%","20%","25%","30%","35%","40%","45%","50%","55%","60%","65%","70%","75%") },
  { "Drag Brake", nil, 0, 100, 0, "%d%%" },
  { "Max Brake", nil, 0, 100, 0, "%d%%" },
  { "Brake Rate", nil, 1, 20, 0, "%d" },
  { "Brake Freq", list("1K", "2K", "3K", "4K", "6K", "8K", "12K", "16K", "Custom") },
  { "Boost Timing", nil, 0, 56, 0, "%d deg" },
  { "Boost Activ.", list("RPM", "Auto") },
  { "Boost Start", nil, 1, 70, 1, "rpm500" },
  { "Boost End", nil, 6, 120, 6, "rpm500" },
  { "Turbo Timing", nil, 0, 56, 0, "%d deg" },
  { "Turbo Delay", list("Instant","0.02s","0.05s","0.1s","0.15s","0.2s","0.25s","0.3s","0.4s","0.5s","0.7s","1.0s") },
  { "Turbo Up", TURBO_RATE },
  { "Turbo Down", TURBO_RATE },
}

-- Rows on screen: 1 = ESC Output, 2 = Program/Exit, 3 = Read, 4..29 = settings, 30 = Write
local ROW_OUT, ROW_PROG, ROW_READ, ROW_FIRST = 1, 2, 3, 4
local ROW_DEFAULTS, ROW_SAVE, ROW_LOAD, ROW_WRITE = #S + 4, #S + 5, #S + 6, #S + 7
local RAW = 35 -- offset of the hidden ESC Raw field

local base            -- field id of the "Hobbywing ESC" folder
local outOptions = { "Off" }
local raw = {}        -- raw value per setting
local escState, valid, dirty, output, message, prog, hasBackup = 0, false, false, 0, "", false, false
local lastField, lastName = 0, ""
local step = "ping"   -- ping, check, options, ready
local pending         -- field id we're waiting for
local chunk, buf = 0, {}
local sentAt, nextPoll = 0, 0
local polling = false -- poll the raw field until the ESC job ends
local sel, top, editing, editVal, confirm = 1, 1, false, 0, false

local function fieldId(row)
  if row == ROW_OUT then return base + 1 end
  if row == ROW_PROG then return base + 2 end
  if row == ROW_READ then return base + 3 end
  if row == ROW_WRITE then return base + 30 end
  if row == ROW_DEFAULTS then return base + 31 end
  if row == ROW_SAVE then return base + 32 end
  if row == ROW_LOAD then return base + 33 end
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

local function shown(i, r)
  local s = S[i]
  if s[2] then return s[2][r + 1] or "?" end
  local v = r + s[5]
  if s[6] == "rpm500" then return string.format("%d", v * 500) end
  return string.format(s[6], v)
end

local function maxRaw(i)
  local s = S[i]
  if s[2] then return #s[2] - 1 end
  return s[4] - s[5]
end
local function minRaw(i)
  local s = S[i]
  if s[2] then return 0 end
  return s[3] - s[5]
end

-- A whole field arrived (all chunks); t = parent, type, name, data...
local function onField(id, t)
  local name, i = cstring(t, 3)
  if id == lastField then lastName = name end
  if step == "check" then
    if name == "ESC Raw" then
      base = id - RAW -- found it (normally the last field)
      step = "options"
    elseif id > 1 and lastField - id < 40 then
      request(id - 1) -- search backwards for it
      return
    else
      message, step = "No ESC support (last: " .. lastName .. " #" .. lastField .. ")", "error"
      return
    end
  end
  if id == base + RAW then
    local v = cstring(t, i)
    escState = string.byte(v, 1) - 48
    valid = string.byte(v, 2) == 49
    dirty = string.byte(v, 3) == 49
    output = string.byte(v, 4) - 48
    prog = string.byte(v, 5) == 49
    hasBackup = string.byte(v, 6) == 49
    for k = 1, #S do raw[k] = string.byte(v, 6 + k) - 1 end
    message = string.sub(v, 7 + #S)
    polling = escState == 1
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
      base = count - FIELDS_IN_FOLDER + 1
      lastField = count
      step = "check"
      request(count)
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
    if not prog then message = "Program ESC first"; return end
    write(fieldId(ROW_READ), 1)
    escState, message = 1, "Reading..."
    refreshSoon()
  elseif sel == ROW_WRITE then
    if not prog then message = "Program ESC first"; return end
    if valid then confirm = "write" end
  elseif sel == ROW_DEFAULTS then
    if not valid then message = "Read the ESC first"; return end
    confirm = "defaults"
  elseif sel == ROW_SAVE then
    if not valid then message = "Read the ESC first"; return end
    confirm = "save"
  elseif sel == ROW_LOAD then
    if not valid then message = "Read the ESC first"; return end
    if not hasBackup then message = "No backup saved"; return end
    confirm = "load"
  elseif sel == ROW_OUT then
    editing, editVal = true, output
  elseif valid then
    editing, editVal = true, raw[sel - ROW_FIRST + 1]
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
  if editVal ~= raw[i] then
    raw[i] = editVal
    local s = S[i]
    write(fieldId(sel), s[2] and editVal or editVal + s[5])
    dirty = true
  end
end

local function adjust(dir)
  local lo, hi
  if sel == ROW_OUT then lo, hi = 0, #outOptions - 1
  else local i = sel - ROW_FIRST + 1; lo, hi = minRaw(i), maxRaw(i) end
  editVal = editVal + dir
  if editVal < lo then editVal = lo end
  if editVal > hi then editVal = hi end
end

local function rowText(row)
  if row == ROW_OUT then
    local v = editing and sel == ROW_OUT and editVal or output
    return "ESC Output", outOptions[v + 1] or "?"
  elseif row == ROW_PROG then
    return prog and "[Exit Prog Mode]" or "[Program ESC]", ""
  elseif row == ROW_READ then
    return "[Read ESC]", ""
  elseif row == ROW_DEFAULTS then
    return "[Load Defaults]", ""
  elseif row == ROW_SAVE then
    return "[Save Backup]", hasBackup and "saved" or ""
  elseif row == ROW_LOAD then
    return "[Load Backup]", hasBackup and "" or "none"
  elseif row == ROW_WRITE then
    return dirty and "[Write to ESC] *" or "[Write to ESC]", ""
  end
  local i = row - ROW_FIRST + 1
  if not valid then return S[i][1], "--" end
  local r = (editing and sel == row) and editVal or raw[i]
  return S[i][1], shown(i, r)
end

local function draw()
  lcd.clear()
  local lines = math.floor(LCD_H / 8) - 2
  lcd.drawText(1, 0, "Hobbywing ESC", INVERS)
  if step ~= "ready" then
    local txt = ({ ping = "Waiting for RX...", check = "Checking RX...", options = "Loading..." })[step] or message
    lcd.drawText(1, 20, txt, SMLSIZE)
    return
  end
  if confirm then
    local q = ({ write = "Write to ESC?", defaults = "Load factory defaults?",
      save = hasBackup and "Overwrite backup?" or "Save backup?", load = "Load backup?" })[confirm]
    lcd.drawText(2, 16, q, 0)
    if confirm == "defaults" or confirm == "load" then lcd.drawText(2, 25, "(Write to save them)", SMLSIZE) end
    if confirm == "save" then lcd.drawText(2, 25, "(settings now on the ESC)", SMLSIZE) end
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
    status = prog and (valid and "" or "Press Read ESC") or "Program ESC, then power-cycle"
  end
  if escState == 1 then status = message end
  lcd.drawText(1, LCD_H - 7, status, SMLSIZE)
end

local function run(event)
  receive()
  poll()
  if confirm then
    if event == EVT_VIRTUAL_ENTER then
      if confirm == "write" then
        write(fieldId(ROW_WRITE), 4) -- confirmed
        escState, message = 1, "Writing..."
      elseif confirm == "defaults" then
        write(fieldId(ROW_DEFAULTS), 4) -- confirmed
        message = "Loading defaults..."
      elseif confirm == "save" then
        write(fieldId(ROW_SAVE), 4)
        message = "Saving backup..."
      else
        write(fieldId(ROW_LOAD), 4)
        message = "Loading backup..."
      end
      confirm = false
      refreshSoon()
    elseif event == EVT_VIRTUAL_EXIT then
      confirm = false
    end
  elseif editing then
    if event == EVT_VIRTUAL_NEXT then adjust(1)
    elseif event == EVT_VIRTUAL_PREV then adjust(-1)
    elseif event == EVT_VIRTUAL_ENTER then commitEdit()
    elseif event == EVT_VIRTUAL_EXIT then editing = false end
  else
    if event == EVT_VIRTUAL_NEXT then sel = math.min(sel + 1, ROW_WRITE)
    elseif event == EVT_VIRTUAL_PREV then sel = math.max(sel - 1, 1)
    elseif event == EVT_VIRTUAL_ENTER and step == "ready" and escState ~= 1 then startEdit()
    elseif event == EVT_VIRTUAL_EXIT then return 1 end
  end
  draw()
  return 0
end

local function init()
  sentAt = 0
end

return { init = init, run = run }
