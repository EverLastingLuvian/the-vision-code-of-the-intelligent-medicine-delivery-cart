该项目包括三个py代码和一个yolo模型。
三个py代码分别是，car1.py、car2.py和lab.py。对于car1.py，里面存放的是小车1的代码，该车主要的任务是完成基础部分和发挥部分，对于car2.py，里面存放的是小车2的代码，这个车的主要任务就是配合小车1完成发挥部分，因此，两个代码的内容会有些不同。
而对于lab.py，这个代码是用来在实际场地进行调节阈值所使用的程序，本次摄像头使用的话是MAIXCAM PRO，可以通过电容屏来调节前两份代码的LAB阈值并且保存下来，而且每次使用都是上次也保存的阈值范围。
对于yolo模型，采用的是yolov5模型进行0-8的数字识别，对于各种情况下看到的数字都做了训练，但是也是我第一次进行这种训练，实际使用可能效果不怎么好，还得大佬见谅。
This project consists of three Python scripts and one YOLO model.
The three Python scripts are car1.py, car2.py, and lab.py—car1.py contains the code for Car 1,whose main tasks include completing both the basic tasks and extended tasks, 
while car2.py holds the code for Car 2,which is primarily responsible for assisting Car 1 in the extended tasks, resulting in slight differences in content between the two scripts.
Meanwhile, lab.py is a program used to calibrate thresholds in real-world environments; 
the project utilizes a MAIXCAM PRO camera, enabling users to adjust and save the LAB color space thresholds for the first two scripts via a capacitive touchscreen, with these thresholds persisted across sessions for subsequent use. 
For the YOLO model, a YOLOv5 architecture is employed for digit recognition (covering digits 0-8), 
and it has been trained on digits under various conditions. However, this is my first attempt at such training, so the practical performance may be suboptimal—your understanding is greatly appreciated.
