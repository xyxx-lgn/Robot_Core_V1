from __future__ import annotations

import argparse
import subprocess
from pathlib import Path

from docx import Document
from docx.shared import Cm
from PIL import Image
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_AUTO_SHAPE_TYPE
from pptx.enum.text import PP_ALIGN
from pptx.util import Cm as PptCm
from pptx.util import Pt


FONT = "Microsoft YaHei"


def unique_cells(row):
    seen = set()
    cells = []
    for cell in row.cells:
        ident = id(cell._tc)
        if ident not in seen:
            seen.add(ident)
            cells.append(cell)
    return cells


def set_merged_row_text(row, title: str, body: str) -> None:
    cells = unique_cells(row)
    if not cells:
        return
    if len(cells) == 1:
        cells[0].text = body
    else:
        cells[0].text = title
        cells[1].text = body


def normalize_image(src: Path, normalized_dir: Path) -> Path:
    normalized_dir.mkdir(parents=True, exist_ok=True)
    dst = normalized_dir / f"{src.stem}_normalized.png"
    if dst.exists():
        return dst
    with Image.open(src) as im:
        if im.mode not in ("RGB", "RGBA"):
            im = im.convert("RGB")
        elif im.mode == "RGBA":
            bg = Image.new("RGB", im.size, (255, 255, 255))
            bg.paste(im, mask=im.getchannel("A"))
            im = bg
        im.save(dst, format="PNG")
    return dst


def add_doc_image(doc: Document, title: str, image_path: Path, width_cm: float = 15.5) -> None:
    p = doc.add_paragraph()
    p.alignment = 1
    run = p.add_run(title)
    run.bold = True

    p_img = doc.add_paragraph()
    p_img.alignment = 1
    p_img.add_run().add_picture(str(image_path), width=Cm(width_cm))


def update_docx(doc_path: Path, output_path: Path, image_dir: Path, video_frame: Path, normalized_dir: Path) -> None:
    doc = Document(str(doc_path))
    table = doc.tables[0]

    row6 = (
        "1. 对2025年5月立项材料进行了复核，进一步明确项目中期阶段围绕“复杂环境下四足机器人自主导航算法研究”展开，"
        "答辩主线聚焦导航链路与实机验证结果。\n"
        "2. 完成绝影Lite2平台资料整理，系统研读感知开发手册、软件接口文档、运动开发手册和SDK资料，梳理平台可用的感知、通信与导航相关接口。\n"
        "3. 结合项目需求，自主确定采用16线激光雷达方案作为核心环境感知手段，并在Lite2平台上开展实机建图与导航验证。\n"
        "4. 完成导航算法总体架构设计，形成“激光感知—地图构建—定位估计—全局规划—局部避障—导航执行”的技术链路。\n"
        "5. 已完成一次基于16线激光雷达的实机建图、存图、初始定位和目标点导航流程验证，获得RViz建图截图、地图文件、定位对齐图、路径规划图及现场导航视频。\n"
        "6. 完成中期审核表、答辩PPT、答辩问答和阶段成果材料整理，为中期答辩和后续结题工作提供文档与实测依据。"
    )
    row8 = (
        "1. 已完成四足机器人自主导航技术路线梳理，并将项目中期成果从“方案设计”推进到“实机流程跑通与结果留存”。\n"
        "2. 已完成绝影Lite2平台16线激光雷达建图、定位与导航的首轮闭环验证，形成从建图到目标点导航的完整结果链。\n"
        "3. 已生成用于导航的地图文件与相关数据文件，包括点云地图文件、二维栅格地图文件及配置文件，具备后续重复验证基础。\n"
        "4. 已形成一批可直接用于中期答辩的阶段性证据，包括RViz过程截图、现场图片以及实机导航视频，增强了成果展示的真实性和说服力。\n"
        "5. 已在现有实机流程基础上明确后续研究入口，可继续围绕SLAM、全局规划与局部避障模块开展参数优化与算法比对。\n"
        "6. 当前阶段成果以技术路线、实机验证结果、接口分析和答辩材料为主，能够支撑后续结题与竞赛材料继续推进。"
    )
    row10 = (
        "拟关注的竞赛方向：\n"
        "1、中国机器人及人工智能大赛；\n"
        "2、中国高校智能机器人创意大赛。\n"
        "后续将结合学校当年组织情况择优报名。"
    )
    row12 = (
        "时间安排一：2026年3月-2026年4月\n"
        "研究计划：整理已获取的实测截图、地图文件和视频资料，继续完善雷达建图、地图保存、定位初始化与导航流程文档。\n"
        "完成人：李广宁、阳石磊、昌文卓。\n"
        "时间安排二：2026年4月-2026年5月\n"
        "研究计划：在现有实机闭环基础上开展全局规划与局部避障模块的参数优化，结合立项方案继续分析A*、DWA等方法与平台流程的适配性。\n"
        "完成人：李广宁、曾程、阳石磊、苏丕武。\n"
        "时间安排三：2026年5月-2026年6月\n"
        "研究计划：完成项目总结、结题材料准备和竞赛材料提炼，补充多场景重复测试结果，进一步完善项目成果展示。\n"
        "完成人：李广宁及项目组全体成员。"
    )

    set_merged_row_text(table.rows[5], "一、已完成的主要工作", row6)
    set_merged_row_text(table.rows[7], "二、已取得的阶段性成果", row8)
    set_merged_row_text(table.rows[9], "三、预参加竞赛情况", row10)
    set_merged_row_text(table.rows[11], "四、下一阶段研究计划、时间安排与完成人", row12)

    doc.add_paragraph("")
    head = doc.add_paragraph()
    head_run = head.add_run("附：阶段实测相关图片")
    head_run.bold = True
    head_run.font.size = Pt(12)

    note = doc.add_paragraph(
        "说明：以下图片来源于2026年3月绝影Lite2平台实机建图、定位与导航验证过程，可作为中期答辩展示的阶段性实测依据。"
    )
    note.paragraph_format.space_after = Pt(6)

    pngs = sorted(image_dir.glob("*.png"))
    jpgs = sorted(image_dir.glob("*.jpg"))
    selected = []
    if len(pngs) >= 1:
        selected.append(("图1 实机建图截图：RViz中点云地图逐步生成", normalize_image(pngs[0], normalized_dir)))
    if len(pngs) >= 6:
        selected.append(("图2 地图保存结果截图：查看生成的地图文件与二维导航图", normalize_image(pngs[5], normalized_dir)))
    if len(pngs) >= 5:
        selected.append(("图3 实机定位与路径规划截图：完成初始定位并生成导航路径", normalize_image(pngs[4], normalized_dir)))
    if jpgs:
        selected.append(("图4 实机导航现场图：机器人在测试场地中完成验证", normalize_image(jpgs[0], normalized_dir)))
    elif video_frame.exists():
        selected.append(("图4 实机导航执行截图：现场视频抽帧", normalize_image(video_frame, normalized_dir)))

    for title, path in selected:
        add_doc_image(doc, title, path)

    tail = doc.add_paragraph("另附实机导航验证视频 1 段：1431860898.mp4（约20.2秒，可在答辩PPT中直接播放）。")
    tail.alignment = 1
    doc.save(str(output_path))


def remove_shape(shape) -> None:
    sp = shape._element
    sp.getparent().remove(sp)


def clear_slide(slide) -> None:
    for shape in list(slide.shapes):
        remove_shape(shape)


def add_textbox(slide, left, top, width, height, text, font_size=20, bold=False, color=(32, 56, 100), align=PP_ALIGN.LEFT):
    box = slide.shapes.add_textbox(left, top, width, height)
    tf = box.text_frame
    tf.word_wrap = True
    p = tf.paragraphs[0]
    p.text = text
    p.alignment = align
    for run in p.runs:
        run.font.name = FONT
        run.font.size = Pt(font_size)
        run.font.bold = bold
        run.font.color.rgb = RGBColor(*color)
    return box


def set_shape_text(shape, text, font_size=None, bold=None, color=None, align=None):
    tf = shape.text_frame
    tf.clear()
    lines = text.split("\n")
    for i, line in enumerate(lines):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.text = line
        if align is not None:
            p.alignment = align
        for run in p.runs:
            run.font.name = FONT
            if font_size is not None:
                run.font.size = Pt(font_size)
            if bold is not None:
                run.font.bold = bold
            if color is not None:
                run.font.color.rgb = RGBColor(*color)


def add_result_box(slide):
    rect = slide.shapes.add_shape(MSO_AUTO_SHAPE_TYPE.ROUNDED_RECTANGLE, PptCm(1.2), PptCm(3.0), PptCm(23.0), PptCm(9.8))
    rect.fill.solid()
    rect.fill.fore_color.rgb = RGBColor(245, 248, 253)
    rect.line.color.rgb = RGBColor(167, 186, 219)
    tf = rect.text_frame
    tf.word_wrap = True
    bullets = [
        "1. 已完成16线激光雷达实机建图，并生成 .pcd / .pgm / .yaml 等地图文件。",
        "2. 已完成 RViz 中 2D Pose Estimate 定位初始化和 2D Nav Goal 目标点下发。",
        "3. 已观察到自动规划路径，并完成一次现场导航执行视频记录。",
        "4. 已形成可直接用于中期答辩的截图 6 张、现场图片若干、视频 1 段。",
        "5. 当前实测结果说明建图—定位—导航流程已经跑通，后续重点转向算法优化与重复验证。",
    ]
    for i, item in enumerate(bullets):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.text = item
        p.level = 0
        for run in p.runs:
            run.font.name = FONT
            run.font.size = Pt(22)
            run.font.color.rgb = RGBColor(34, 49, 79)
    return rect


def add_picture_fit(slide, image_path: Path, left, top, width, height):
    slide.shapes.add_picture(str(image_path), left, top, width=width, height=height)


def add_two_image_result_slide(slide, title: str, subtitle: str, left_image: Path, left_caption: str, right_image: Path, right_caption: str, slide_no: int):
    clear_slide(slide)
    add_textbox(slide, PptCm(0.9), PptCm(0.55), PptCm(23.0), PptCm(1.0), title, font_size=24, bold=True, color=(26, 43, 75))
    add_textbox(slide, PptCm(0.95), PptCm(1.75), PptCm(28.0), PptCm(0.8), subtitle, font_size=16, color=(80, 88, 104))
    add_picture_fit(slide, left_image, PptCm(0.9), PptCm(2.8), PptCm(12.2), PptCm(11.2))
    add_picture_fit(slide, right_image, PptCm(13.6), PptCm(2.8), PptCm(12.2), PptCm(11.2))
    add_textbox(slide, PptCm(1.1), PptCm(14.35), PptCm(11.8), PptCm(1.5), left_caption, font_size=14, color=(60, 68, 84), align=PP_ALIGN.CENTER)
    add_textbox(slide, PptCm(13.8), PptCm(14.35), PptCm(11.8), PptCm(1.5), right_caption, font_size=14, color=(60, 68, 84), align=PP_ALIGN.CENTER)
    add_textbox(slide, PptCm(24.0), PptCm(18.0), PptCm(1.0), PptCm(0.6), str(slide_no), font_size=12, color=(60, 60, 60), align=PP_ALIGN.CENTER)


def add_video_slide(prs: Presentation, title: str, subtitle: str, video_path: Path, poster_image: Path, side_image: Path, slide_no: int):
    layout = prs.slide_layouts[min(5, len(prs.slide_layouts) - 1)]
    slide = prs.slides.add_slide(layout)
    if slide.shapes.title is not None:
        set_shape_text(slide.shapes.title, title, font_size=24, bold=True, color=(26, 43, 75))
    else:
        add_textbox(slide, PptCm(0.9), PptCm(0.55), PptCm(23.0), PptCm(1.0), title, font_size=24, bold=True, color=(26, 43, 75))
    add_textbox(slide, PptCm(0.95), PptCm(1.75), PptCm(28.0), PptCm(0.8), subtitle, font_size=16, color=(80, 88, 104))
    slide.shapes.add_movie(
        str(video_path),
        PptCm(1.0),
        PptCm(3.0),
        PptCm(21.0),
        PptCm(11.8),
        poster_frame_image=str(poster_image),
        mime_type="video/mp4",
    )
    add_textbox(slide, PptCm(1.2), PptCm(15.15), PptCm(20.6), PptCm(1.3), "单击左侧视频封面可直接播放实机导航录像（约20.2秒）", font_size=15, color=(48, 63, 96), align=PP_ALIGN.CENTER)
    slide.shapes.add_picture(str(side_image), PptCm(23.0), PptCm(3.5), width=PptCm(8.5))
    add_textbox(slide, PptCm(22.8), PptCm(13.1), PptCm(9.0), PptCm(2.2), "现场照片\n绝影Lite2完成导航验证", font_size=16, bold=True, color=(35, 54, 88), align=PP_ALIGN.CENTER)
    add_textbox(slide, PptCm(24.0), PptCm(18.0), PptCm(1.0), PptCm(0.6), str(slide_no), font_size=12, color=(60, 60, 60), align=PP_ALIGN.CENTER)
    return slide


def move_slide(prs: Presentation, old_index: int, new_index: int) -> None:
    sld_id_lst = prs.slides._sldIdLst
    slides = list(sld_id_lst)
    slide = slides[old_index]
    sld_id_lst.remove(slide)
    sld_id_lst.insert(new_index, slide)


def update_pptx(ppt_path: Path, output_path: Path, image_dir: Path, video_frame: Path, normalized_dir: Path) -> None:
    prs = Presentation(str(ppt_path))
    slides = prs.slides

    replacements = {
        (2, 1): ("立项方向是复杂地形自主探索与救援，中期阶段重点围绕导航链路与实机验证展开", 14, False, (80, 88, 104)),
        (2, 11): ("本阶段已经完成一次基于Lite2平台的实机建图、定位和导航流程验证，答辩重点是把链路和结果讲清楚。", 18, False, (35, 54, 88)),
        (2, 15): ("明确绝影Lite2作为研究平台，并自主确定采用16线激光雷达方案作为核心感知手段。", 18, False, (35, 54, 88)),
        (2, 17): ("完成导航算法总体架构设计，并完成首轮建图、定位、导航实测验证。", 18, False, (35, 54, 88)),
        (2, 19): ("形成后续算法优化、结题整理与竞赛转化安排。", 18, False, (35, 54, 88)),
        (2, 20): ("本阶段已完成平台资料梳理、导航方案设计和一次实测闭环验证，中期汇报既讲技术路线，也展示真实运行结果。", 14, False, (80, 88, 104)),
        (3, 1): ("围绕绝影Lite2平台建立统一的感知与接口基座，并完成16线激光雷达实机验证", 14, False, (80, 88, 104)),
        (3, 15): ("结合项目需求，自主确定采用16线激光雷达方案。", 18, False, (35, 54, 88)),
        (3, 17): ("在Lite2平台上完成建图、定位和导航实测，验证兼容性。", 18, False, (35, 54, 88)),
        (3, 19): ("把精力集中到建图、定位和导航算法链路，而不是额外硬件加装。", 18, False, (35, 54, 88)),
        (3, 24): ("本阶段已完成基于16线激光雷达的建图、存图、定位与导航实测，说明该平台能够支撑后续算法优化和结题工作。", 14, False, (80, 88, 104)),
        (7, 1): ("目前已经完成立项复核、资料梳理、方案聚焦和实机验证四个阶段", 14, False, (80, 88, 104)),
        (7, 18): ("确定中期围绕导航算法，并明确先跑通实机流程再做算法优化", 16, False, (35, 54, 88)),
        (7, 22): ("实机验证", 18, True, (35, 54, 88)),
        (7, 23): ("完成建图、定位、导航闭环测试并整理答辩图片视频", 16, False, (35, 54, 88)),
        (8, 1): ("本阶段完成平台资料梳理、传感器方案确定和实机流程跑通", 14, False, (80, 88, 104)),
        (8, 9): ("结合项目需求，自主确定采用16线激光雷达方案作为环境感知核心。", 16, False, (35, 54, 88)),
        (8, 11): ("形成‘先跑通平台流程、再细化算法参数’的实施策略。", 16, False, (35, 54, 88)),
        (8, 13): ("完成中期审核表、答辩PPT，并补充实测图片和视频材料。", 16, False, (35, 54, 88)),
        (13, 1): ("当前问题已从“是否能跑起来”转向“如何进一步做深做实”", 14, False, (80, 88, 104)),
        (13, 5): ("问题1：当前实测更多是平台流程验证", 16, True, (35, 54, 88)),
        (13, 7): ("原因：本阶段首先要跑通建图、定位和导航闭环。", 15, False, (35, 54, 88)),
        (13, 9): ("应对：先保留当前实测链路，后续再做全局规划和局部避障参数优化。", 15, False, (35, 54, 88)),
        (13, 11): ("后续：围绕立项中的规划与避障方案开展对比验证。", 15, False, (35, 54, 88)),
        (13, 13): ("问题2：测试场地和次数还不够多", 16, True, (35, 54, 88)),
        (13, 15): ("原因：目前已完成首轮实测，场景规模仍较小。", 15, False, (35, 54, 88)),
        (13, 17): ("应对：继续补充不同场地、不同起终点的重复测试。", 15, False, (35, 54, 88)),
        (13, 19): ("后续：增加路径长度、转弯和障碍条件。", 15, False, (35, 54, 88)),
        (13, 21): ("问题3：答辩中容易被追问创新性", 16, True, (35, 54, 88)),
        (13, 23): ("原因：基础算法本身并非首次提出。", 15, False, (35, 54, 88)),
        (13, 25): ("应对：强调创新在四足平台上的工程集成和实机闭环验证。", 15, False, (35, 54, 88)),
        (13, 27): ("后续：用更多实测结果支撑这一点。", 15, False, (35, 54, 88)),
        (14, 1): ("这页重点说明：创新在四足平台上的工程化落地和验证，而不在单个算法命名", 14, False, (80, 88, 104)),
        (14, 5): ("创新点1：将前期二维雷达SLAM导航经验迁移到Lite2四足平台的16线激光场景中，形成可复现的上手流程。", 15, False, (35, 54, 88)),
        (14, 7): ("创新点2：自主确定16线激光雷达方案，并完成建图、定位和导航的实机闭环验证。", 15, False, (35, 54, 88)),
        (14, 9): ("创新点3：不是单独强调算法名称，而是把三维感知、二维导航表达、平台接口和现场运行结果统一起来。", 15, False, (35, 54, 88)),
        (14, 11): ("可行性基础：平台资料、实测图片、地图文件和导航视频都已具备，后续工作可继续向算法优化和结题整理推进。", 15, False, (35, 54, 88)),
        (15, 1): ("后续工作将以实机结果整理、算法优化和竞赛转化为主", 14, False, (80, 88, 104)),
        (15, 11): ("形成建图、定位和导航的实测结果汇总与答辩材料。", 16, False, (35, 54, 88)),
        (15, 17): ("中国高校智能机器人创意大赛", 16, False, (35, 54, 88)),
        (15, 19): ("结合学校当年组织情况择优申报", 16, False, (35, 54, 88)),
        (15, 23): ("在现有实机流程基础上继续优化导航参数。", 16, False, (35, 54, 88)),
        (15, 25): ("围绕立项中的全局规划与局部避障方案做进一步验证。", 16, False, (35, 54, 88)),
        (15, 27): ("把图片、视频和地图文件沉淀为结题与竞赛材料。", 16, False, (35, 54, 88)),
        (16, 1): ("中期阶段已经完成从技术路线梳理到实机闭环验证的关键过渡", 16, False, (80, 88, 104)),
        (16, 5): ("1. 项目中期进展与立项方向保持一致，核心仍是四足机器人自主导航能力研究。\n2. 已完成绝影Lite2平台资料梳理，并自主确定采用16线激光雷达方案开展实测。\n3. 已完成建图、存图、初始定位、目标点导航的首轮实机验证，并形成图片和视频证据。\n4. 下一阶段将继续在现有实测基础上推进算法优化、重复验证和结题材料整理。", 19, False, (35, 54, 88)),
        (16, 8): ("图示：实机建图与导航验证结果", 13, False, (90, 94, 104)),
        (16, 9): ("谢谢各位老师，请批评指正。", 15, True, (58, 73, 103)),
    }
    for (slide_idx, shape_idx), (text, font_size, bold, color) in replacements.items():
        align = PP_ALIGN.CENTER if (slide_idx, shape_idx) == (16, 9) else None
        set_shape_text(slides[slide_idx].shapes[shape_idx], text, font_size=font_size, bold=bold, color=color, align=align)

    add_result_box(slides[10])
    set_shape_text(slides[10].shapes[1], "这一阶段已经形成可展示、可回答、可追问的实测结果与材料基础", font_size=10, color=(80, 88, 104))

    pngs = sorted(image_dir.glob("*.png"))
    jpgs = sorted(image_dir.glob("*.jpg"))
    build_left = normalize_image(pngs[0], normalized_dir)
    build_right = normalize_image(pngs[5] if len(pngs) >= 6 else pngs[2], normalized_dir)
    nav_left = normalize_image(pngs[3], normalized_dir)
    nav_right = normalize_image(pngs[4], normalized_dir)
    poster_image = normalize_image(video_frame if video_frame.exists() else jpgs[0], normalized_dir)
    robot_photo = normalize_image(jpgs[0], normalized_dir) if jpgs else poster_image
    video_path = next(iter(sorted(image_dir.glob("*.mp4"))), None)

    slide17 = prs.slides.add_slide(prs.slide_layouts[min(5, len(prs.slide_layouts) - 1)])
    slide18 = prs.slides.add_slide(prs.slide_layouts[min(5, len(prs.slide_layouts) - 1)])
    add_two_image_result_slide(
        slide17,
        "实机建图结果展示",
        "已完成16线激光雷达建图与地图文件保存，以下为本次测试最关键的结果图",
        build_left,
        "建图过程中 RViz 点云地图逐步生成",
        build_right,
        "保存得到地图文件，并查看生成的二维导航地图",
        17,
    )
    add_two_image_result_slide(
        slide18,
        "实机定位与路径规划结果",
        "已完成初始定位、目标点下发与路径规划显示，导航结果具备现场展示条件",
        nav_left,
        "完成初始定位后，地图与当前位姿对齐",
        nav_right,
        "下发导航目标点后，局部与全局路径同时显示",
        18,
    )
    if video_path is not None:
        add_video_slide(
            prs,
            "实机导航视频演示",
            "PPT内嵌现场导航录像，可在答辩时直接播放给评委查看",
            video_path,
            poster_image,
            robot_photo,
            19,
        )

    # Insert the new result slides before the conclusion slide.
    start = len(prs.slides) - (3 if video_path is not None else 2)
    move_slide(prs, start, 16)
    move_slide(prs, start + 1, 17)
    if video_path is not None:
        move_slide(prs, start + 2, 18)

    # Update the conclusion slide number after insertion.
    final_number = 20 if video_path is not None else 19
    if len(prs.slides[-1].shapes) > 10:
        set_shape_text(prs.slides[-1].shapes[10], str(final_number), font_size=12, color=(60, 60, 60), align=PP_ALIGN.CENTER)

    prs.save(str(output_path))


def extract_video_frame(image_dir: Path) -> Path:
    videos = sorted(image_dir.glob("*.mp4"))
    output = image_dir / "video_frame_nav_exec.jpg"
    if output.exists():
        return output
    if not videos:
        return output
    video = videos[0]
    cmd = ["ffmpeg", "-y", "-ss", "00:00:10", "-i", str(video), "-frames:v", "1", str(output)]
    subprocess.run(cmd, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return output


def copy_self(script_src: Path, target_dir: Path) -> None:
    target = target_dir / "update_midterm_real_validation.py"
    target.write_text(script_src.read_text(encoding="utf-8"), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--final-dir", required=True)
    args = parser.parse_args()

    final_dir = Path(args.final_dir)
    image_dir = final_dir / "图片素材"
    normalized_dir = final_dir / "过程文件_生成素材"
    ppt_path = next(final_dir.glob("中期答辩PPT_导航算法重做版_最终收口版.pptx"))
    doc_path = next(final_dir.glob("大学生创新训练计划项目中期审核表-已填写_最终收口版.docx"))
    video_frame = extract_video_frame(image_dir)

    ppt_out = final_dir / "中期答辩PPT_导航算法重做版_最终收口版_实测优化版.pptx"
    doc_out = final_dir / "大学生创新训练计划项目中期审核表-已填写_最终收口版_实测优化版.docx"

    update_docx(doc_path, doc_out, image_dir, video_frame, normalized_dir)
    update_pptx(ppt_path, ppt_out, image_dir, video_frame, normalized_dir)
    copy_self(Path(__file__), final_dir)

    print(f"PPT: {ppt_out}")
    print(f"DOC: {doc_out}")
    print(f"FRAME: {video_frame}")


if __name__ == "__main__":
    main()
