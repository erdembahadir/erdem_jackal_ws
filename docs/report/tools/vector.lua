-- vector.lua: in the PDF (LaTeX) build use figures/diag_<name>.pdf (vector, zoomable) instead of the PNG when it exists.
local function exists(p) local f = io.open(p, 'r'); if f then f:close(); return true end; return false end
function Image(img)
  if FORMAT:match('latex') then
    local pdf = img.src:gsub('%.png$', '.pdf')
    if pdf ~= img.src and img.src:match('figures/diag_') and exists(pdf) then img.src = pdf end
  end
  return img
end
