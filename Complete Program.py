import rtde_control
import rtde_receive
import numpy as np
import time
import math
import rtde_io
import cv2
from PIL import Image, ImageDraw
import colorsys
import copy
import csv

# Initialize the webcam (0 is typically the default camera)
cap = cv2.VideoCapture(2)

imgCopy = np.zeros((480,640,3))

robot_ip = "172.23.49.91"
rtde_port = 30004
Stackheight = 2
image = 0
# For sending command
Vel = .05 #speed of spray gun in m/s
Mark1XY = np.array([.757,.037])#topleft
Mark2XY = np.array([.563,.036])
Mark3XY = np.array([.752,-.159])
PicLoc = np.array([.65,-.05,.2])
PicOrien = np.array([[1,0,0],[0,0,-1]])
# For sending commands
rtde_c = rtde_control.RTDEControlInterface(robot_ip)

# For receiving data
rtde_r = rtde_receive.RTDEReceiveInterface(robot_ip)

rtde_IO = rtde_io.RTDEIOInterface(robot_ip)
width = 640
height = 480
rgb = np.zeros( (width, height, 3))

def ptToAngle(X,Y,Z,PicOrien): #X,Y,Z are numbers, Zorientation is a numpy matrix,
    #also need joint lengths (JointLength5)
    P = (X**2+Y**2)**.5#XY Distance
    #Distance laterally
    toolRotation = np.pi/2 #for turning the tool with the last joint correctly
    ToolLength = .06
    B = .17415
    C = .11985
    R1 = .6127
    R2 = .57155
    JointLength5 = .1485
    A = B+JointLength5
    offset56 = 0
    ZOrientation = PicOrien[1]
    RT5 = PicOrien[0]
    P = np.array([X,Y,Z])
    Q = P-ZOrientation*ToolLength-RT5*JointLength5-np.cross(RT5,ZOrientation)*offset56
    
    LQ = (Q[0]**2+Q[1]**2)**.5
    T1 = math.atan2(Q[1],Q[0])-math.asin(B/LQ)+np.pi
    beta = math.atan2(RT5[0],RT5[1])
    if RT5[2] != 0:
        Z4 = (RT5[0]**2+RT5[1]**2)*math.sin(beta+T1)/RT5[2]
        RT4 = 1/math.sqrt(1+Z4**2)*np.array([-math.cos(T1),-math.sin(T1),Z4])
    else:
        Z4 = -math.inf
        RT4 = np.array([0,0,-1])
    RT3 = np.array([math.sin(T1),-math.cos(T1),0])
    S = Q-RT4*C-RT3*B
    T3 = np.pi-math.acos((np.linalg.norm(S)**2-R1**2-R2**2)/(-2*R1*R2))
    T2 = -math.acos((-np.linalg.norm(S)**2-R1**2+R2**2)/(-2*R1*np.linalg.norm(S)))-math.atan2(S[2],math.sqrt(S[0]**2+S[1]**2))
    T4 = -math.atan2(Z4,1)-T2-T3-np.pi/2
    #RT3 = np.array([math.cos(T1)*math.cos(T2+T3),math.cos(T1)*math.sin(T2+T3),math.sin(T1)])
    T5 = math.acos(np.dot(RT3,RT5)-1e-8)
    T6 = math.acos(np.dot(ZOrientation,RT4))
    a,b,c,d,e,f = rtde_r.getActualQ()
    
    while abs(T1 - a) > np.pi:
        T1 -= (T1-a)/abs(T1-a)*2*np.pi
    
    if np.dot(np.cross(RT4,RT3),RT5) < 0:
        T5 = -T5
    if np.dot(np.cross(RT4,RT5),ZOrientation) > 0:
        T6 = -T6
    T6 += toolRotation
    return T1,T2,T3,T4,T5,T6

def TakePic():
    global PicLoc
    global PicOrien
    global image
    global rbg
    T1, T2, T3, T4, T5, T6 = ptToAngle(PicLoc[0],PicLoc[1],PicLoc[2],PicOrien)
    rtde_c.moveJ([T1,T2,T3,T4,T5,T6],.35,.35)    
    #take picture
    ret, frame = cap.read()
    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    image = Image.fromarray(frame)
    image.resize((480,640))

    for x in range(width):
        for y in range(height):
            r, g, b = image.getpixel((x, y))
            rgb[x,y] = [r,g,b]    
    
def PickUp(X,Y,Z,Orien):
    Orient = np.array([Orien,[0,0,-1]])
    T1, T2, T3, T4, T5, T6 = ptToAngle(X,Y,Z+.1,Orient)
    rtde_c.moveJ([T1,T2,T3,T4,T5,T6],.35,.35)
    T1, T2, T3, T4, T5, T6 = ptToAngle(X,Y,Z,Orient)
    rtde_c.moveJ([T1,T2,T3,T4,T5,T6],.15,.15)
    rtde_IO.setStandardDigitalOut(0, True)
    time.sleep(2)
    T1, T2, T3, T4, T5, T6 = ptToAngle(X,Y,Z+.2,Orient)
    rtde_c.moveJ([T1,T2,T3,T4,T5,T6],.15,.15)
    
def DropOff():
    global Stackheight
    Stackheight += 1
    DropLoc = np.array([-.5,0,-.163])
    DeltaX = .035
    DeltaZ = .024
    Total = 0
    n = 1
    while Total < Stackheight:
        Total = (n**2+n)/2
        n += 1
    X = DropLoc[0] + DeltaX*(n-1) - .5*DeltaX*(n+Stackheight-Total)
    Y = DropLoc[1]
    Z = DropLoc[2] +((n-1)-(Total-Stackheight))*DeltaZ
    Orient = np.array([[0,1,0],[0,0,-1]])    
    T1, T2, T3, T4, T5, T6 = ptToAngle(X,Y,Z+.2,Orient)
    rtde_c.moveJ([T1,T2,T3,T4,T5,T6],.25,.45)
    T1, T2, T3, T4, T5, T6 = ptToAngle(X,Y,Z,Orient)
    rtde_c.moveJ([T1,T2,T3,T4,T5,T6],.15,.15)
    rtde_IO.setStandardDigitalOut(0, False)
    time.sleep(2)
    T1, T2, T3, T4, T5, T6 = ptToAngle(X,Y,Z+.2,Orient)
    rtde_c.moveJ([T1,T2,T3,T4,T5,T6],.15,.15)
    
def IDLoc(R,C, Mark1RC, Mark2RC, Mark3RC):

    global Mark1XY
    global Mark2XY
    global Mark3XY
    V1XY = Mark2XY-Mark1XY
    V2XY = Mark3XY-Mark1XY
    V1RC = Mark2RC-Mark1RC
    V2RC = Mark3RC-Mark1RC

    A = (C-Mark1RC[1]-V2RC[1]*(R-Mark1RC[0])/V2RC[0])/V1RC[1]/(1-V1RC[0]*V2RC[1]/(V1RC[1]*V2RC[0]))#R-Mark1RC[0]-Mark3RC[0]/Mark3RC[1]*(C-Mark1RC[1])/(Mark2RC[0]-(Mark2RC[1]/Mark3RC[1])*Mark3RC[0])
    B = (R-Mark1RC[0]-A*V1RC[0])/V2RC[0]
 
    Location = Mark1XY + A*V1XY + B*V2XY    
    return Location

def IDPhotoMarker():
    global image
    global highestValue
    global labels
    global equiv
    global rbg
    global imgCopy
    global img2
    row = 480
    col = 640
    
    img = image.resize((col,row), Image.Resampling.LANCZOS)

    width, height = img.size
    
    hsv_img = Image.new("HSV", (width, height))

    for x in range(width):
        for y in range(height):
            r, g, b = img.getpixel((x, y))
            # Normalize RGB values to the range [0, 1] for colorsys
            h, s, v = colorsys.rgb_to_hsv(r / 255.0, g / 255.0, b / 255.0)
            # Scale HSV values back to the range [0, 255] for Pillow's HSV mode
            hsv_img.putpixel((x, y), (int(h * 255), int(s * 255), int(v * 255)))



    img2 = np.asarray(hsv_img)
    labels = np.zeros((row,col))
    equiv = []
    highestValue = 0


    def checkEquiv(l1, l2, i, j):
        global equiv
        global highestValue
        l1 = int(l1)
        l2 = int(l2)
        global labels
        if l1 > 0 and l2 > 0:
            if l1 > l2:
                label1 = l2
                label2 = l1
            else:
                label1 = l1
                label2 = l2
            found = 0
            for k in range(len(equiv)):
                if label2 == equiv[k][1]:
                    if equiv[k][0] == label1:
                        labels[i,j] = label1
                    elif equiv[k][0] < label1:
                        label1 = equiv[k][0]
                        labels[i,j] = label1
                    else:
                        equiv[k][0] = label1
                        labels[i,j] = label1
                    found = 1
                    break
                elif label1 == equiv[k][1]:
                    label1 = equiv[k][0]
                    equiv.append([label1,label2])
                    labels[i,j] = label1
                    found = 1
                    break
            for k in range(len(equiv)):
                if label2 == equiv[k][0]:
                    equiv[k][0] = label1
                    labels[i,j] = label1
                    found = 1
                    break
            if found == 0 and label1 != label2:
                equiv.append([label1,label2])                
        elif l1>0 or l2>0:
            if l1 > l2:
                label1 = l1
            elif l2 >l1:
                label1 = l2
            for k in range(len(equiv)):
                if label1 == equiv[k][1]:
                    label1 = equiv[k][0] 
                    break
            labels[i,j] = label1
            
        else:
            highestValue+=1
            labels[i,j] = highestValue
            return
        return 

            
    #find Majiang tiles by hue
    for i in range(row):
        for j in range(col):
            if img2[i,j,0] > 2 and img2[i,j,0] < 36 and rgb[j,i,0] > 220:
                imgCopy[i,j] = [0,0,0]
                label1 = 0
                label2 = 0
                if i > 0:
                    label1 = int(labels[i-1,j])
                if j > 0:
                    label2 = int(labels[i,j-1])
                #print(i,j,label1,label2)
                checkEquiv(label1,label2, i, j)
            else:
                imgCopy[i,j] = img2[i,j]


    setsize = [[0,0]]
    print("Step1")
    positions = [0]*highestValue
    for i in range(len(positions)):
        positions[i] = []
    for i in range(row):
        for j in range(col):
            currentLabel = int(labels[i,j])
            if currentLabel > 0:
                found = 0
                for k in range(len(equiv)):
                
                    if equiv[k][1] == currentLabel:
                        labels[i,j] = equiv[k][0]
                        found = 0
                        for l in range(len(setsize)):
                            if setsize[l][0] == equiv[k][0]:
                                setsize[l][1] += 1
                                found = 1
                                break
                        if found == 0:
                            setsize.append([equiv[k][0],1])
                        found = 1
                        break
                if found == 0:
                    for l in range(len(setsize)):
                        if setsize[l][0] == currentLabel:
                            found = 1
                            setsize[l][1] += 1
                    if found == 0:
                        setsize.append([currentLabel,1])
            currentLabel = int(labels[i,j])-1
            try:
                positions[currentLabel].append([i,j])
            except:
                a = 1
    reducedSet  = []
    reducedsize = []
    reducedPositions = []
    for i in range(len(setsize)):
        if setsize[i][1] > 50:
            reducedSet.append(setsize[i][0])
            reducedsize.append(setsize[i][1])
            reducedPositions.append(positions[setsize[i][0]-1])
                               
    reducedList = list(reducedSet)
    reducedrow = [0]*len(reducedList)
    reducedcol = [0]*len(reducedList)

    theta = [0]*len(reducedList)

    print("Step2")


    for i in range(len(reducedPositions)):
        for j in range(len(reducedPositions[i])):
            X = reducedPositions[i][j][0]
            Y = reducedPositions[i][j][1]
            if j == 0:
                left = -X
                llocation = [X,Y]
                right = Y
                rlocation = [X,Y]
                top = Y
                tlocation = [X,Y]
                bottom = -Y
                blocation = [X,Y]
                topleft = -X+Y
                tllocation = [X,Y]
                topright = X+Y
                trlocation = [X,Y]
                bottomleft = -X-Y
                bllocation = [X,Y]
                bottomright = X-Y
                brlocation = [X,Y]
            if -X > left:
                left = -X
                llocation = [X,Y]
            if Y > top:
                top = Y
                tlocation = [X,Y]
            if X > right:
                right = X
                rlocation = [X,Y]
            if -Y > bottom:
                bottom = -Y
                blocation = [X,Y]
            if -Y+X > bottomright:
                bottomright = -Y+X
                brlocation = [X,Y]
            if -X-Y > bottomleft:
                bottomleft = -X-Y
                bllocation = [X,Y]
            if Y+X > topright:
                topright = Y+X
                trlocation = [X,Y]
            if -X+Y > topleft:
                topleft = -X+Y
                tllocation = [X,Y]
        
        D1 = abs(((llocation[0]-rlocation[0])**2+(llocation[1]-rlocation[1])**2)**.5-((tlocation[0]-blocation[0])**2+(tlocation[1]-blocation[1])**2)**.5)
        D2 = abs(((tllocation[0]-brlocation[0])**2+(tllocation[1]-brlocation[1])**2)**.5-((trlocation[0]-bllocation[0])**2+(trlocation[1]-bllocation[1])**2)**.5)
         
        if D1 < D2:
            if ((llocation[0]-blocation[0])**2+(llocation[1]-blocation[1])**2)**.5 < ((tlocation[0]-llocation[0])**2+(tlocation[1]-llocation[1])**2)**.5:
                theta[i] = math.atan2((tlocation[1]-llocation[1]),(tlocation[0]-llocation[0]))
            else:
                theta[i] = math.atan2((blocation[1]-llocation[1]),(blocation[0]-llocation[0]))
        else:
            if ((tllocation[0]-trlocation[0])**2+(tllocation[1]-trlocation[1])**2)**.5 < ((tllocation[0]-bllocation[0])**2+(tllocation[1]-bllocation[1])**2)**.5:
                theta[i] = math.atan2((tllocation[1]-bllocation[1]),(tllocation[0]-bllocation[0]))
            else:
                theta[i] = math.atan2((tllocation[1]-trlocation[1]),(tllocation[0]-trlocation[0]))

                           
            
    for i in range(row):
        for j in range(col):
            for k in range(len(reducedList)):
                if labels[i,j] == reducedList[k]:
                    reducedrow[k] += i
                    reducedcol[k] += j
                    break
    for i in range(len(reducedList)):
        reducedrow[i] = int(reducedrow[i]/reducedsize[i])
        reducedcol[i] = int(reducedcol[i]/reducedsize[i])
    maxValue = -math.inf
    for i in range(len(reducedSet)):
        if -reducedrow[i]-reducedcol[i] > maxValue:
            maxValue = -reducedrow[i]-reducedcol[i]
            Mark1RC = np.array([reducedrow[i],reducedcol[i]])
    maxValue = -math.inf
    for i in range(len(reducedSet)):
        if reducedrow[i] > maxValue:
            maxValue = reducedrow[i]
            m2Position = i
            Mark2RC = np.array([reducedrow[i],reducedcol[i]])
    maxValue = -math.inf
    for i in range(len(reducedSet)):
        if reducedcol[i] > maxValue:
            maxValue = reducedcol[i]
            Mark3RC = np.array([reducedrow[i],reducedcol[i]])
     
    return Mark1RC, Mark2RC, Mark3RC

def IDPhotoMajiang():
    global image
    global highestValue
    global labels
    global equiv2
    global rbg
    global imgCopy
    global img2
    
    row = 480
    col = 640
    
    img = image.resize((col,row), Image.Resampling.LANCZOS)

    width, height = img.size
    hsv_img = Image.new("HSV", (width, height))


    labels = np.zeros((row,col))
    equiv2 = []
    highestValue = 0

    def checkEquiv2(l1, l2, i, j):
        global equiv2
        global highestValue
        l1 = int(l1)
        l2 = int(l2)
        global labels
        if l1 > 0 and l2 > 0:
            if l1 > l2:
                label1 = l2
                label2 = l1
            else:
                label1 = l1
                label2 = l2
            found = 0
            for k in range(len(equiv2)):
                if label2 == equiv2[k][1]:
                    if equiv2[k][0] == label1:
                        labels[i,j] = label1
                    elif equiv2[k][0] < label1:
                        label1 = equiv2[k][0]
                        labels[i,j] = label1
                    else:
                        equiv2[k][0] = label1
                        labels[i,j] = label1
                    found = 1
                    break
                elif label1 == equiv2[k][1]:
                    label1 = equiv2[k][0]
                    equiv2.append([label1,label2])
                    labels[i,j] = label1
                    found = 1
                    break
            for k in range(len(equiv2)):
                if label2 == equiv2[k][0]:
                    equiv2[k][0] = label1
                    labels[i,j] = label1
                    found = 1
                    break
            if found == 0 and label1 != label2:
                equiv2.append([label1,label2])                
        elif l1>0 or l2>0:
            if l1 > l2:
                label1 = l1
            elif l2 >l1:
                label1 = l2
            for k in range(len(equiv2)):
                if label1 == equiv2[k][1]:
                    label1 = equiv2[k][0] 
                    break
            labels[i,j] = label1
            
        else:
            highestValue+=1
            labels[i,j] = highestValue
            return
        return 

            
    #find Majiang tiles by hue
    for i in range(row):
        for j in range(col):
            if img2[i,j,0] > 80 and img2[i,j,0] < 252 and rgb[j,i,2] > 210:
                imgCopy[i,j] = [0,0,255]
                label1 = 0
                label2 = 0
                if i > 0:
                    label1 = int(labels[i-1,j])
                if j > 0:
                    label2 = int(labels[i,j-1])
                #print(i,j,label1,label2)
                checkEquiv2(label1,label2, i, j)
            




    with open("array.csv", "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerows(labels)


    setsize = [[0,0]]
    print("Step1")
    positions = [0]*highestValue
    for i in range(len(positions)):
        positions[i] = []
    for i in range(row):
        for j in range(col):
            currentLabel = int(labels[i,j])
            if currentLabel > 0:
                found = 0
                for k in range(len(equiv2)):
                
                    if equiv2[k][1] == currentLabel:
                        labels[i,j] = equiv2[k][0]
                        found = 0
                        for l in range(len(setsize)):
                            if setsize[l][0] == equiv2[k][0]:
                                setsize[l][1] += 1
                                found = 1
                                break
                        if found == 0:
                            setsize.append([equiv2[k][0],1])
                        found = 1
                        break
                if found == 0:
                    found = 0
                    for l in range(len(setsize)):
                        if setsize[l][0] == currentLabel:
                            found = 1
                            setsize[l][1] += 1
                    if found == 0:
                        setsize.append([currentLabel,1])
                currentLabel = int(labels[i,j])-1
                try:
                    positions[currentLabel].append([i,j])
                except:
                    print(currentLabel,len(positions))
    reducedSet  = []
    reducedsize = []
    reducedPositions = []
    print(setsize)
    for i in range(len(setsize)):
        if setsize[i][1] > 100:
            reducedSet.append(setsize[i][0])
            reducedsize.append(setsize[i][1])
            reducedPositions.append(positions[setsize[i][0]-1])
    print("Found " , len(reducedSet))
    reducedList = list(reducedSet)
    reducedrow = [0]*len(reducedList)
    reducedcol = [0]*len(reducedList)

    theta = [0]*len(reducedList)

    print("Step2")


    for i in range(len(reducedPositions)):
        for j in range(len(reducedPositions[i])):
            X = reducedPositions[i][j][0]
            Y = reducedPositions[i][j][1]
            if j == 0:
                left = -X
                llocation = [X,Y]
                right = Y
                rlocation = [X,Y]
                top = Y
                tlocation = [X,Y]
                bottom = -Y
                blocation = [X,Y]
                topleft = -X+Y
                tllocation = [X,Y]
                topright = X+Y
                trlocation = [X,Y]
                bottomleft = -X-Y
                bllocation = [X,Y]
                bottomright = X-Y
                brlocation = [X,Y]
            if -X > left:
                left = -X
                llocation = [X,Y]
            if Y > top:
                top = Y
                tlocation = [X,Y]
            if X > right:
                right = X
                rlocation = [X,Y]
            if -Y > bottom:
                bottom = -Y
                blocation = [X,Y]
            if -Y+X > bottomright:
                bottomright = -Y+X
                brlocation = [X,Y]
            if -X-Y > bottomleft:
                bottomleft = -X-Y
                bllocation = [X,Y]
            if Y+X > topright:
                topright = Y+X
                trlocation = [X,Y]
            if -X+Y > topleft:
                topleft = -X+Y
                tllocation = [X,Y]
        
        D1 = abs(((llocation[0]-rlocation[0])**2+(llocation[1]-rlocation[1])**2)**.5-((tlocation[0]-blocation[0])**2+(tlocation[1]-blocation[1])**2)**.5)
        D2 = abs(((tllocation[0]-brlocation[0])**2+(tllocation[1]-brlocation[1])**2)**.5-((trlocation[0]-bllocation[0])**2+(trlocation[1]-bllocation[1])**2)**.5)
         
        if D1 < D2:
            if ((llocation[0]-blocation[0])**2+(llocation[1]-blocation[1])**2)**.5 < ((tlocation[0]-llocation[0])**2+(tlocation[1]-llocation[1])**2)**.5:
                theta[i] = math.atan2((tlocation[1]-llocation[1]),(tlocation[0]-llocation[0]))
            else:
                theta[i] = math.atan2((blocation[1]-llocation[1]),(blocation[0]-llocation[0]))
        else:
            if ((tllocation[0]-trlocation[0])**2+(tllocation[1]-trlocation[1])**2)**.5 < ((tllocation[0]-bllocation[0])**2+(tllocation[1]-bllocation[1])**2)**.5:
                theta[i] = math.atan2((tllocation[1]-bllocation[1]),(tllocation[0]-bllocation[0]))
            else:
                theta[i] = math.atan2((tllocation[1]-trlocation[1]),(tllocation[0]-trlocation[0]))

                           
            
    for i in range(row):
        for j in range(col):
            for k in range(len(reducedList)):
                if labels[i,j] == reducedList[k]:
                    reducedrow[k] += i
                    reducedcol[k] += j
                    break
    print(reducedrow)
    for i in range(len(reducedList)):
        reducedrow[i] = int(reducedrow[i]/reducedsize[i])
        reducedcol[i] = int(reducedcol[i]/reducedsize[i])
    lineHalfLength = 20
    if len(reducedSet) != 0:
        LX1 = reducedcol[0]-lineHalfLength*math.sin(theta[0])
        LY1 = reducedrow[0]-lineHalfLength*math.cos(theta[0])
        R = reducedrow[0]
        C = reducedcol[0]
    else:
        LX1 = 0
        LY1 = 0
        R = 0
        C = 0
    imgBlack = imgCopy.astype(np.uint8)
    imgBlack = Image.fromarray(imgBlack, 'HSV')
    imgBlack.show()
    return R, C, LX1, LY1
    for i in range(row):
        for j in range(col):
            if labels[i,j] in reducedSet:
                imgCopy[i,j] = [0,0,255]
    
running = True

while running == True:
    TakePic()
    print("Photo finished")
    Mark1RC, Mark2RC, Mark3RC = IDPhotoMarker()

    R, C, LX, LY = IDPhotoMajiang()
    if R == 0 and C == 0:
        running = False
        break
    
    LocationCenter = IDLoc(R,C,Mark1RC, Mark2RC, Mark3RC)
    LocationCenter[0] -= .038
    LocationCenter[1] -= .038
    LocationAlign = IDLoc(LY,LX,Mark1RC, Mark2RC, Mark3RC)
    theta = math.atan2(LocationCenter[1]-LocationAlign[1],LocationCenter[0]-LocationAlign[0])
    Orien = np.array([math.cos(theta),math.sin(theta),0])
    print(Mark1RC, Mark2RC, Mark3RC, R, C, LocationCenter)
    
    if abs(LocationCenter[0]-.6) <.3 and abs(LocationCenter[1]) <.3:
        PickUp(LocationCenter[0],LocationCenter[1],-.147,Orien)
    else:
        print("Error")
    DropOff()
