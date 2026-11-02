-- vector.lua: in the PDF (LaTeX) build use figures/diag_<name>.pdf (vector, zoomable) instead of the PNG when it exists.
local function exists(p) local f = io.open(p, 'r'); if f then f:close(); return true end; return false end
function Image(img)
  -- docx-width: page-filling figures, so that the caption stays on the same DOCX page (still >= 8 pt at A4, 1.8 cm margins)
  local dw = img.attributes['docx-width']
  img.attributes['docx-width'] = nil
  if dw and FORMAT:match('docx') then img.attributes['width'] = dw end
  if FORMAT:match('latex') then
    local pdf = img.src:gsub('%.png$', '.pdf')
    if pdf ~= img.src and img.src:match('figures/diag_') and exists(pdf) then img.src = pdf end
  end
  return img
end

-- PDF only: long code spans, paths and DOIs may break at any separator instead of running over the margin (xurl handles \url).
local function tex_escape(t)
  return (t:gsub('[\\{}$&#%%_^~]', function(c)
    if c == '\\' then return '\\textbackslash{}' elseif c == '~' then return '\\textasciitilde{}' elseif c == '^' then return '\\textasciicircum{}' end
    return '\\' .. c
  end))
end
local function breakable(t)
  -- break opportunity after separators (escaped text: keep \_ together)
  local e = tex_escape(t)
  e = e:gsub('([/%.:=,|%-])', '%1\\allowbreak{}'):gsub('\\_', '\\_\\allowbreak{}')
  return e
end
function Code(c)
  if FORMAT:match('latex') then return pandoc.RawInline('latex', '\\texttt{' .. breakable(c.text) .. '}') end
end
function Str(s)
  if not FORMAT:match('latex') then return nil end
  local doi = s.text:match('^doi:(10%..+)$')
  if doi then
    return pandoc.RawInline('latex', '\\href{https://doi.org/' .. doi:gsub('%%', '\\%%') .. '}{\\nolinkurl{doi:' .. doi:gsub('%%', '\\%%') .. '}}')
  end
  if #s.text > 22 and s.text:find('[/_]') then return pandoc.RawInline('latex', breakable(s.text)) end
end
