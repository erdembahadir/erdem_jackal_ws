--[[ crossref.lua: numbered figures and tables with captions, and references to them, the same in DOCX and PDF.

  Figure:  ![Caption text](figures/x.png){#fig:name width=90%}
  Table:   ::: {#tbl:name}
           Table: Caption text
           | a | b |
           ...
           :::
  Reference in the text: @fig:name, @tbl:name  ->  "Figure 3", "Table 2" (or the prefixes in the metadata
  figure-prefix / table-prefix, e.g. "Şekil", "Tablo").
  Section:  ## Heading {#sec:name}, reference @sec:name  ->  "section 5.3" (numbered as --number-sections does).

  The caption gets "Figure n: " in front; LaTeX's own numbering is switched off in the PDF header (labelformat=empty), so both
  outputs show the same numbers. An unknown reference is left as "??name" and reported on stderr.
]]

local fig_n, tbl_n = 0, 0
local numbers = {}
local fig_prefix, tbl_prefix = 'Figure', 'Table'

local function prefix_caption(caption, label)
  -- caption.long is a list of blocks; put the label in front of the first one
  local first = caption.long[1]
  if first and (first.t == 'Plain' or first.t == 'Para') then
    first.content:insert(1, pandoc.Space())
    first.content:insert(1, pandoc.Strong(pandoc.Str(label .. ':')))
  else
    caption.long:insert(1, pandoc.Plain({pandoc.Strong(pandoc.Str(label .. ':'))}))
  end
  return caption
end

local function number_blocks(doc)
  local meta = doc.meta
  if meta['figure-prefix'] then fig_prefix = pandoc.utils.stringify(meta['figure-prefix']) end
  if meta['table-prefix'] then tbl_prefix = pandoc.utils.stringify(meta['table-prefix']) end
  local counts = {}
  for _, b in ipairs(doc.blocks) do
    if b.t == 'Header' and not b.classes:includes('unnumbered') then
      counts[b.level] = (counts[b.level] or 0) + 1
      for l = b.level + 1, 6 do counts[l] = nil end
      if b.identifier:match('^sec:') then
        numbers[b.identifier] = 'section\u{00A0}' .. table.concat(counts, '.', 1, b.level)
      end
    end
  end
  doc.blocks = doc.blocks:walk({
    Figure = function(f)
      if f.identifier:match('^fig:') then
        fig_n = fig_n + 1
        numbers[f.identifier] = fig_prefix .. '\u{00A0}' .. fig_n
        f.caption = prefix_caption(f.caption, fig_prefix .. ' ' .. fig_n)
      end
      return f
    end,
    Div = function(d)
      if d.identifier:match('^tbl:') then
        tbl_n = tbl_n + 1
        numbers[d.identifier] = tbl_prefix .. '\u{00A0}' .. tbl_n
        local label = tbl_prefix .. ' ' .. tbl_n
        d.content = d.content:walk({
          Table = function(t)
            t.caption = prefix_caption(t.caption, label)
            return t
          end
        })
      end
      return d
    end,
  })
  return doc
end

local function resolve(doc)
  doc.blocks = doc.blocks:walk({
    Cite = function(c)
      local id = c.citations[1].id
      if id:match('^fig:') or id:match('^tbl:') or id:match('^sec:') then
        if numbers[id] then return pandoc.Str(numbers[id]) end
        io.stderr:write('crossref: unknown reference ' .. id .. '\n')
        return pandoc.Str('??' .. id)
      end
    end
  })
  return doc
end

return {
  {Pandoc = number_blocks},
  {Pandoc = resolve},
}
