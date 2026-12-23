"""Print a four-page quick reference from this review's saved scientific figures."""

from pathlib import Path

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D

HERE = Path(__file__).resolve().parent
W, H = 595, 842
ink, soft, blue, teal = "#152c42", "#445b70", "#2961a6", "#087867"
mpl.rcParams.update({"font.family": ["Lato", "DejaVu Sans"], "pdf.fonttype": 42})
paper = "https://arxiv.org/pdf/2603.16853v2#page=6"
luo = "https://www.cs.columbia.edu/~yonghao/siga15/luo-Legolization.pdf#page=7"
manual = ("https://www.universal-robots.com/manuals/EN/PDF/SW5_25_1/user-manual-UR5e-PDF_online/"
          "710-965-00_UR5e_User_Manual_en_Global.pdf#page=182")
code = ("https://github.com/intelligent-control-lab/BrickSim/blob/"
        "f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/assembly.cppm")


def label(f, x, y, text, size=12, color=ink, weight="normal", right=False, link=None):
    f.text(x/W, 1-y/H, text, size=size, va="top", ha="right" if right else "left",
           linespacing=1.36, color=color, weight=weight, url=link)


def rule(f, y):
    f.add_artist(Line2D([39/W,1-39/W],[1-y/H]*2, color="#bdceda", lw=.65))


def page(pdf, number, topic, title, lead, fig, rows, source, link, detail):
    f = plt.figure(figsize=(W/72,H/72), dpi=100, facecolor="white")
    label(f,39,29,"ROBRICKLAB    /    "+topic.upper(),9.5,teal,"heavy")
    label(f,W-39,29,"22 DEC 2026     •     0"+str(number)+" / 04",9.5,soft,"bold",True)
    rule(f,50)
    label(f,39,68,title,25.5,ink,"heavy")
    label(f,39,111,lead,13,soft)
    img = plt.imread(HERE / "figures" / (fig+".png"))
    h = img.shape[0]/img.shape[1]*562
    ax = f.add_axes((16.5/W, 1-(277+h/2)/H, 562/W, h/H))
    ax.imshow(img, interpolation="none")
    ax.set_axis_off()
    rule(f,414)
    for k,(heading,body) in enumerate(rows):
        y = 436+110*k
        label(f,39,y+1,str(k+1).zfill(2),13,teal,"heavy")
        label(f,73,y,heading,15,ink,"heavy")
        label(f,73,y+26,body,11.9)
    rule(f,772)
    label(f,39,787,source,9.8,blue,"bold",link=link)
    label(f,W-39,787,"Read more in "+detail,9.8,soft,"bold",True)
    label(f,39,807,"MuJoCo 3.4.0     /     RoBrickLab b9e5427     /     BrickSim f852149     /     calibration/fidelity_review",9,soft)
    f.canvas.draw()
    for item in f.texts:
        bounds = item.get_window_extent()
        assert bounds.x0 >= 0 and bounds.x1 < f.bbox.width, item.get_text()
    pdf.savefig(f, dpi=160)
    plt.close(f)


with PdfPages(HERE/"quick-guide.pdf", metadata={"Title":"RoBrickLab and BrickSim | Practical guide",
                                              "CreationDate":None}) as pdf:
    page(pdf,1,"Simulation review","How close is RoBrickLab?",
         "Keep MuJoCo for pickup and design experiments. The seated joint calculation\nclosely follows BrickSim. The biggest gap comes earlier, when bricks meet.",
         "drops",[
             ("The strength calculation has a solid starting point",
              "The main numerical class matches BrickSim. All 10,214 saved load cases\nreproduced. All 162 project tests passed. These checks show that the code\nbehaves consistently. They cannot establish accuracy on your own bricks."),
             ("The three drop patterns agree with the paper",
              "The optional BRICKSIM setting reproduced 27 saved results across three\napproximate builds. The bench and guitar split. The bookshelf stayed together.\nThe original settings stopped early in all three central control tests."),
             ("Seven real collapses went undetected by BrickSim",
              "The paper reports 243 correct calls in 250 physical builds. BrickSim caught\n11 of the 18 collapses. The download lacks the individual real outcomes.\nRoBrickLab’s physical accuracy is unknown. No new Isaac or hardware run.")],
         "Source    Wen et al.  ·  Table II and Fig. 8",paper,"findings.md")
    page(pdf,2,"Gripping","Did the robot make the right joint?",
         "Count pickup, seating and retention separately. A placement one stud away\ncan be mechanically strong and still ruin the build.",
         "joining",[
             ("Measure the brick inside the jaws after lifting",
              "A 4 mm pickup error along the long edge left a 3.97 mm placement error.\nCorrecting the wrist once cut it to 0.033 mm with perfect sensing. Test\ncamera errors and slip before expecting this precision on a robot."),
             ("Detect the press while it happens",
              "The jaw lesson accepted 0.467 N. BrickSim requires at least 1 N during\ncontact. A temporary top layer let its checker see 1.012 N after 46 ms.\nThat was a candidate. The replay did not actually attach the bricks."),
             ("Verify the actual studs after letting go",
              "Use contact to find the connected pair, column, row and turn. Try an 8 mm\nerror, a hover and a tilted brick. Then move the two fingers into the persistent\nbuilder. Today that builder uses suction.")],
         "Source    BrickSim  ·  Installed contact checker",code,"plan.md")
    page(pdf,3,"Building","Which design can carry more?",
         "When a beam bends, the neighboring ends can press against each other.\nThe current model misses this support inside a connected group.",
         "beams",[
             ("Add sideways pressure before ranking long beams",
              "In this separate physical study, connectors on top delayed failure to beam 11.\nThe current calculation said 5. Adding pressure at the seams moved it to 10.\nThat change is isolated in a test. It has not been applied to the simulator."),
             ("Check the effect on your own layouts",
              "Among 209 connected layouts with clear decisions, adding side pressure\nchanged two verdicts. A further case was inconclusive in the original model.\nThe download has no physical labels to tell which prediction was better."),
             ("Leave room for bending",
              "For a 21-brick staircase, the strength model estimated 15.51 mm of sag.\nThe visible MuJoCo links moved less than 0.001 mm. Both are calculations.\nMeasure the end height before trusting the next placement target.")],
         "Source    Luo et al.  ·  Fig. 7, physical beam test",luo,"findings.md")
    page(pdf,4,"Calibration","Your first measurements",
         "Start with a secured, guarded bench fixture. Catch falling weights. Have the lab\nassess the robot setup separately. The numbers below are worked examples.",
         "lever",[
             ("Label the parts and keep some aside",
              "Record size, mass and wear. Check instrument zero and known loads. First\nmeasure how the jaws slip on a loose brick. Then press with a guided holder.\nRecord force, depth and whether the correct studs stayed engaged."),
             ("Find the interval where separation occurs",
              "Shift one 2 × 4 by three columns. Include the hanger. If 80 g holds and 82 g\nfails, record both. Moving the weight just 0.5 mm farther changes the turning\neffect by as much as adding 2 g at 20 mm. Measure the arm carefully."),
             ("Test on fresh parts and a different build",
              "Fit one grip setting. Measure bending separately on a staircase with two\nstuds of offset. Check the untouched parts, then a different bridge. Count\nevery predicted hold that actually failed. Keep uncertain results visible.")],
         "Safety    UR5e  ·  Risk assessment",manual,"lab.md")
