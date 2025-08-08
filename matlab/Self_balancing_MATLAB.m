% realtime plot for mpu6050

arduino=serial('/dev/cu.usbmodem1421','BaudRate',9600);
fopen(arduino);

passo=1;
interv=1000;
t=1;

z3=[];
x=[];
while (t<interv)
	y=fscanf(arduino,'%d');
    
    x=[x t];
    
    z3=[z3 y(1)];
    
    plot(x , z3);
    title('Motor Speed');
    axis([0,interv,-300,300]);
    grid
    t=t+passo;
    drawnow;
end
fclose(arduino);
