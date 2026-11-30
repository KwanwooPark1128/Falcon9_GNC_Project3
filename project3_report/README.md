# LaTeX Report Template

## Installation (Ubuntu / Debian)

A few TeX Live packages and `latexmk` are required to compile this template:

```bash
sudo apt install texlive-latex-base texlive-latex-recommended texlive-latex-extra \
  texlive-fonts-recommended texlive-fonts-extra texlive-pictures texlive-lang-german latexmk
sudo apt install --no-install-recommends texlive-plain-generic
```

## Build PDF

Compiles `main.tex` into `main.pdf` and removes temporary auxiliary files (add `.aux`, `.log`, `.out`, `.fls`, `.fdb_latexmk` to `.gitignore`):

```bash
latexmk -pdf main.tex   # compile main.pdf
latexmk -c              # clean auxiliary files
```

## Usage

- **Add chapters:** Create a `.tex` file in `content/` and include it in `main.tex` via `\input{content/your_chapter}`.
- **Add figures:** Place images in `fig/` and include them with `\includegraphics{fig/your_image.pdf}` (logos go in `fig/resources/`).
- **Use acronyms:** Define acronyms in `content/acronyms.tex` (loaded via `acro`) and use `\ac{KEY}` in text so they expand automatically on first use.
- **Customize template:** Edit `template/settings.tex` to change the accent color (hex), header text (1–3 lines), or top-right logo.
- **Document options:** Set language (`english`/`german`), font (`helvet`/`times`/`palatino`/`libertine`), and layout (`onecolumn`/`twocolumn`) at the top of `main.tex`.
