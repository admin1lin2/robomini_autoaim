#!/usr/bin/env python3
"""把 docs/technical_report.md 渲染为 A4 PDF（仅用 matplotlib，无需 LaTeX）。

用法：
    MPLCONFIGDIR=/tmp/mpl python3 tools/md_to_pdf.py \
        docs/technical_report.md docs/technical_report.pdf
"""

import os
import re
import sys

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.image as mpimg
import matplotlib.lines as mlines
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

FONT_TTC = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
font_manager.fontManager.addfont(FONT_TTC)
FONT = font_manager.FontProperties(fname=FONT_TTC).get_name()
plt.rcParams["font.sans-serif"] = [FONT, "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

PAGE_W, PAGE_H = 8.27, 11.69
MARGIN_X, MARGIN_Y = 0.72, 0.72
USABLE_W = PAGE_W - 2 * MARGIN_X

STYLES = {
    "h1": dict(size=20, weight="bold", before=14, after=10),
    "h2": dict(size=15, weight="bold", before=12, after=7),
    "h3": dict(size=12, weight="bold", before=9, after=5),
    "body": dict(size=10, weight="normal", before=0, after=5),
    "bullet": dict(size=10, weight="normal", before=0, after=3),
    "quote": dict(size=10, weight="normal", before=2, after=6),
    "code": dict(size=8.2, weight="normal", before=4, after=8),
    "table": dict(size=8.2, weight="normal", before=4, after=8),
    "caption": dict(size=8.5, weight="normal", before=2, after=8),
}


def cjk_len(text):
    """粗略字符宽度：CJK 记 1.0，ASCII 记 0.55。"""
    n = 0.0
    for ch in text:
        n += 1.0 if ord(ch) > 0x2E80 else 0.55
    return n


def wrap(text, max_units):
    """按字符宽度把一段文本折成多行。

    Args:
        text: 输入文本（可含中文）。
        max_units: 每行允许的“字符宽度”单位（CJK 记 1.0，ASCII 记 0.55）。

    Returns:
        折行后的字符串列表。
    """
    lines = []
    cur = ""
    cur_w = 0.0
    for ch in text:
        w = 1.0 if ord(ch) > 0x2E80 else 0.55
        if cur_w + w > max_units and cur:
            # 尽量在空格处断行
            pos = cur.rfind(" ")
            if pos > len(cur) * 0.5:
                lines.append(cur[:pos])
                cur = cur[pos + 1:] + ch
                cur_w = cjk_len(cur)
            else:
                lines.append(cur)
                cur = ch
                cur_w = w
        else:
            cur += ch
            cur_w += w
    if cur:
        lines.append(cur)
    return lines


def units_for(size, weight="normal"):
    """计算给定字号下一行可容纳的字符宽度单位。

    Args:
        size: 字号（pt）。
        weight: 字重（当前仅作占位，保持接口稳定）。

    Returns:
        可用宽度（pt）除以单字宽度（约 size*0.95）。
    """
    # 可用宽度（pt）/ 单字宽度（约 size*0.95）
    return USABLE_W * 72.0 / (size * 0.95)


def clean_inline(text):
    """去掉 Markdown 行内标记（粗体、行内代码、链接）。

    Args:
        text: 单行 Markdown 文本。

    Returns:
        纯文本。
    """
    text = re.sub(r"\*\*(.+?)\*\*", r"\1", text)
    text = re.sub(r"`(.+?)`", r"\1", text)
    text = re.sub(r"\[(.+?)\]\((.+?)\)", r"\1", text)
    return text


def parse(md_text):
    """把 Markdown 文本解析为可渲染的块列表。

    Args:
        md_text: Markdown 源文本。

    Returns:
        块列表，元素为 (kind, payload)；kind 见调用处。
    """
    blocks = []
    lines = md_text.splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].rstrip()
        if line.startswith("```"):
            code = []
            i += 1
            while i < len(lines) and not lines[i].startswith("```"):
                code.append(lines[i].rstrip())
                i += 1
            blocks.append(("code", code))
            i += 1
            continue
        if line.startswith("!["):
            m = re.match(r"!\[(.*?)\]\((.*?)\)", line)
            if m:
                blocks.append(("image", (m.group(1), m.group(2))))
            i += 1
            continue
        if line.startswith("# "):
            blocks.append(("h1", clean_inline(line[2:])))
        elif line.startswith("## "):
            blocks.append(("h2", clean_inline(line[3:])))
        elif line.startswith("### "):
            blocks.append(("h3", clean_inline(line[4:])))
        elif line.strip() == "---":
            blocks.append(("rule", ""))
        elif line.strip() == ">":
            pass
        elif line.startswith("> "):
            blocks.append(("quote", clean_inline(line[2:])))
        elif line.startswith("* ") or line.startswith("- "):
            blocks.append(("bullet", clean_inline(line[2:])))
        elif re.match(r"^\d+\.\s", line):
            blocks.append(("bullet", clean_inline(line)))
        elif line.startswith("|"):
            rows = []
            while i < len(lines) and lines[i].strip().startswith("|"):
                rows.append(lines[i].strip())
                i += 1
            blocks.append(("table", rows))
            continue
        elif line.strip() == "":
            pass
        else:
            blocks.append(("body", clean_inline(line)))
        i += 1
    return blocks


class PdfBuilder:
    """简易 A4 PDF 排版器（基于 matplotlib，支持中文与图片）。

    该类负责分页、文本段落、代码块、表格与图片的绘制。
    """

    def __init__(self, path):
        """打开 PDF 输出文件并创建首页。

        Args:
            path: 输出 PDF 路径。
        """
        self.pdf = PdfPages(path)
        self.page = None
        self.y = 0.0
        self.page_no = 0
        self.new_page()

    def new_page(self):
        """结束当前页并创建新页，重置绘制光标 y。"""
        if self.page is not None:
            self.pdf.savefig(self.page, bbox_inches=None)
            plt.close(self.page)
        self.page = plt.figure(figsize=(PAGE_W, PAGE_H), dpi=150)
        self.page.patch.set_facecolor("white")
        self.y = PAGE_H - MARGIN_Y
        self.page_no += 1
        self.page.text(PAGE_W - MARGIN_X, 0.32, f"{self.page_no}", ha="right", va="center",
                       fontsize=8, color="#888888", fontproperties=font_manager.FontProperties(fname=FONT_TTC))
        self.page.text(MARGIN_X, 0.32, "ROBOMINI 2027 · 能量机关视觉自瞄技术报告",
                       ha="left", va="center", fontsize=8, color="#888888",
                       fontproperties=font_manager.FontProperties(fname=FONT_TTC))

    def ensure(self, h):
        """确保当前页剩余高度足够；不足则自动换页。

        Args:
            h: 需要的垂直高度（英寸）。
        """
        if self.y - h < MARGIN_Y:
            self.new_page()

    def text(self, text, size=10, weight="normal", indent=0.0, before=0.0, after=0.0,
             mono=False, color="#111111"):
        self.y -= before / 72.0
        line_h = size * 1.55 / 72.0
        units = units_for(size) - indent / (USABLE_W) * units_for(size)
        wrapped = wrap(text, units) if not mono else [text]
        for ln in wrapped:
            self.ensure(line_h)
            self.page.text((MARGIN_X + indent) / PAGE_W, self.y / PAGE_H, ln,
                           ha="left", va="top", fontsize=size, color=color,
                           fontproperties=font_manager.FontProperties(
                               fname=FONT_TTC, size=size, weight=weight))
            self.y -= line_h
        self.y -= after / 72.0

    def image(self, path, caption=""):
        """插入一张图片（按可用宽度缩放），并可选添加图注。

        Args:
            path: 图片路径（相对路径按 Markdown 文件目录解析）。
            caption: 图注文本。
        """
        if not os.path.isabs(path):
            path = os.path.join(os.path.dirname(self.md_path), path)
        if not os.path.exists(path):
            self.text(f"[缺图: {path}]", size=9, color="#aa0000")
            return
        img = mpimg.imread(path)
        h_in = USABLE_W * img.shape[0] / img.shape[1]
        max_h = PAGE_H - 2 * MARGIN_Y - 0.6
        if h_in > max_h:
            h_in = max_h
        self.y -= 8 / 72.0
        self.ensure(h_in + 0.35)
        ax = self.page.add_axes([MARGIN_X / PAGE_W, (self.y - h_in) / PAGE_H,
                                 USABLE_W / PAGE_W, h_in / PAGE_H])
        ax.imshow(img)
        ax.axis("off")
        self.y -= h_in + 0.22
        if caption:
            self.text(caption, size=8.5, color="#555555", after=6)

    def close(self):
        """结束最后一页并关闭 PDF 文件。"""
        if self.page is not None:
            self.pdf.savefig(self.page, bbox_inches=None)
            plt.close(self.page)
        self.pdf.close()


def main(md_path, pdf_path):
    """把 Markdown 技术报告渲染为 PDF。

    Args:
        md_path: 输入 Markdown 路径。
        pdf_path: 输出 PDF 路径。
    """
    with open(md_path, "r", encoding="utf-8") as f:
        blocks = parse(f.read())
    builder = PdfBuilder(pdf_path)
    builder.md_path = md_path

    # 封面
    builder.y = PAGE_H * 0.66
    builder.text("ROBOMINI 2027 机甲杯", size=26, weight="bold", after=10)
    builder.text("能量机关视觉自瞄算法", size=26, weight="bold", after=18)
    builder.text("技术报告", size=22, weight="bold", after=24)
    builder.text("算法考核：灯效识别 / 相机显示 / 位姿解算 / 仿真击打", size=12, color="#444444", after=8)
    builder.text("C++17 · ROS 2 Jazzy · OpenCV · Gazebo Harmonic", size=11, color="#444444", after=8)
    builder.text("2026 年 11 月", size=11, color="#444444", after=8)
    builder.new_page()

    for kind, payload in blocks:
        if kind == "h1":
            builder.y -= 6 / 72.0
            builder.text(payload, size=STYLES["h1"]["size"], weight="bold",
                         before=STYLES["h1"]["before"], after=STYLES["h1"]["after"])
        elif kind == "h2":
            builder.text(payload, size=STYLES["h2"]["size"], weight="bold",
                         before=STYLES["h2"]["before"], after=STYLES["h2"]["after"])
        elif kind == "h3":
            builder.text(payload, size=STYLES["h3"]["size"], weight="bold",
                         before=STYLES["h3"]["before"], after=STYLES["h3"]["after"])
        elif kind == "rule":
            builder.y -= 4 / 72.0
            builder.ensure(6 / 72.0)
            builder.page.add_artist(mlines.Line2D(
                [MARGIN_X / PAGE_W, (PAGE_W - MARGIN_X) / PAGE_W],
                [builder.y / PAGE_H, builder.y / PAGE_H],
                color="#cccccc", lw=0.8, transform=builder.page.transFigure))
            builder.y -= 6 / 72.0
        elif kind == "quote":
            builder.text(payload, size=10, indent=0.18, color="#444444",
                         before=STYLES["quote"]["before"], after=STYLES["quote"]["after"])
        elif kind == "bullet":
            builder.text("• " + payload, size=10, indent=0.16,
                         before=STYLES["bullet"]["before"], after=STYLES["bullet"]["after"])
        elif kind == "code":
            for ln in payload:
                builder.text(ln if ln else " ", size=8.2, mono=True, color="#222222")
            builder.y -= STYLES["code"]["after"] / 72.0
        elif kind == "table":
            for ln in payload:
                if re.match(r"^\|[\s:|-]+\|$", ln):
                    continue
                cells = [c.strip() for c in ln.strip().strip("|").split("|")]
                builder.text("   ".join(cells), size=8.2, color="#222222")
            builder.y -= STYLES["table"]["after"] / 72.0
        elif kind == "image":
            alt, path = payload
            builder.image(path, alt if not alt.startswith("系统") else "")
        else:
            builder.text(payload, size=10, before=0, after=5)
    builder.close()
    print(f"PDF 已生成: {pdf_path}")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print("用法: md_to_pdf.py <input.md> <output.pdf>")
        sys.exit(1)
    main(sys.argv[1], sys.argv[2])
