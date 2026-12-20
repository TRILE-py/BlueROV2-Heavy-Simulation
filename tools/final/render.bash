#!/usr/bin/env bash
set -eu
p=docs/final_results
profile=$(mktemp -d)
export HOME="$profile" XDG_RUNTIME_DIR="$profile" SAL_USE_VCLPLUGIN=svp
libreoffice -env:UserInstallation=file://"$profile" --headless --convert-to pdf --outdir "$p" "$p"/*FINAL.docx "$p"/*FINAL.pptx
for f in "$p"/*FINAL.pdf;do pdfinfo "$f" |grep Pages;done
