from PIL import Image, ImageDraw

from algorithms.custom_shape import ANCHOR, GRID_RADIUS
from visualization.dashboard import BG, MINT, MUTED, PANEL, RED, RULE, WHITE, font


class ShapeEditor:
    width, height = 408, 458
    cell_size = 40
    grid_left, grid_top = 64, 75

    def __init__(self):
        self.cells = {ANCHOR}
        self.open = False
        self.message = ""

    def position(self, width, height):
        return (width-self.width)//2,(height-self.height)//2

    def click(self, x, y, capacity):
        if not (0 <= x < self.width and 0 <= y < self.height):
            return None
        column = (x-self.grid_left)//self.cell_size
        row = (y-self.grid_top)//self.cell_size
        size = 2*GRID_RADIUS+1
        if 0 <= column < size and 0 <= row < size:
            tile = (column-GRID_RADIUS,GRID_RADIUS-row)
            self.message = ""
            if tile == ANCHOR:
                self.message = "The center tile anchors the shape."
            elif tile in self.cells:
                self.cells.remove(tile)
            elif len(self.cells) < capacity:
                self.cells.add(tile)
            else:
                self.message = f"This fleet has {capacity} modules. Remove a tile first."
            return "update"
        if 401 <= y <= 435:
            if 24 <= x <= 115:
                self.cells = {ANCHOR}
                self.message = ""
            elif 125 <= x <= 220:
                self.open = False
            elif 230 <= x <= 383:
                return "build"
        return "update"

    def render(self, capacity, online):
        card = Image.new("RGB",(self.width,self.height),BG)
        draw=ImageDraw.Draw(card)
        draw.rectangle((0,0,self.width-1,self.height-1),outline=RULE,width=2)
        draw.text((24,17),"Draw a shape",font=font(21,True),fill=WHITE)
        draw.text((24,49),"Click tiles to add or remove blocks. Keep edges connected.",font=font(11),fill=MUTED)
        size=2*GRID_RADIUS+1
        for row in range(size):
            for col in range(size):
                tile=(col-GRID_RADIUS,GRID_RADIUS-row)
                x,y=self.grid_left+col*self.cell_size,self.grid_top+row*self.cell_size
                selected,anchor=tile in self.cells,tile==ANCHOR
                draw.rounded_rectangle((x,y,x+36,y+36),radius=4,fill="#315c52" if selected else PANEL,
                                       outline=MINT if selected else RULE)
                if anchor:
                    draw.ellipse((x+13,y+13,x+23,y+23),fill=MINT)
        draw.text((24,363),f"{len(self.cells)} / {capacity} tiles   ·   {online} modules powered on",font=font(11,True),fill=MUTED)
        message = self.message or "Each tile is one module. The dotted tile is the anchor."
        words = message.split()
        lines = [""]
        for word in words:
            candidate=(lines[-1]+" "+word).strip()
            if draw.textlength(candidate,font=font(10))>360:
                lines.append(word)
            else:
                lines[-1]=candidate
        for i,line in enumerate(lines[:2]):
            draw.text((24,378+i*11),line,font=font(10),fill=RED if self.message else MUTED)
        for left,right,label,primary in ((24,115,"Clear",False),(125,220,"Close",False),(230,383,"Build live",True)):
            draw.rounded_rectangle((left,401,right,435),radius=6,fill="#214139" if primary else PANEL,
                                   outline=MINT if primary else RULE)
            draw.text(((left+right)/2,418),label,font=font(12,True),fill=MINT if primary else WHITE,anchor="mm")
        return card
