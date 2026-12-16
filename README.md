# Actuator-selection-for-4-DOF-cylindric-type-robot
Analysis for worst and best configurations of a 4 DOF cylindric robot, using Matlab code
A continuación, procedemos con los siguientes comandos. Primero, importamos el modelo de URDF. 
El formato de datos tiene que ser en fila.
%% 1. Importar el modelo desde el URDF
robot = importrobot('scara_4dof.urdf');
robot.DataFormat = 'row';

Mostramos la estructura detallada y los parámetros de objetos complejos en la ventana de comandos.
showdetails(robot);   % Verifica nombres de links y límites de articulaciones

Después, aplicamos la cinemática inversa al robot.
%% 2. Solucionador de cinemática inversa
ik = inverseKinematics('RigidBodyTree', robot);

Aplicamos los grados de libertad de inclinación (alabeo, cabeceo, guiñada) y los ejes cartesianos (x, y, z).
% Pesos [Roll Pitch Yaw X Y Z]
% SCARA 4 GDL: solo controla Yaw y posición XYZ
pesos = [0 0 1 1 1 1];

Devolvemos la configuración inicial del robot.
configInicial = homeConfiguration(robot);


 Posición X,Y,Z de la pose deseada y ángulo 45º de la guiñada.
%% 3. Pose deseada
posDeseada = [0.40, 0.15, 0.22];          % X, Y, Z [m]
yawDeseado = deg2rad(45);

Convierte un conjunto de ángulos de Euler en una matriz de transformación homogénea de 4x4 que representa una rotación pura en el espacio 3D.
orientacionDeseada = eul2tform([yawDeseado, 0, 0], 'ZYX');

Convertir un vector de traslación 3D en una matriz de transformación homogénea de 4x4
poseObjetivo = trvec2tform(posDeseada) * orientacionDeseada;

Resolvemos la cinemática inversa
%% 4. Resolver IK
[configSolucion, info] = ik('end_effector', poseObjetivo, pesos, configInicial);
Verificamos el resultado, marcando el estado del solver, el error de pose y las iteraciones. 
Si el error de posición es mayor que 10-3, el punto deberá estar fuera del espacio de trabajo.
%% 5. Verificar resultado
fprintf('Estado del solver: %s\n', info.Status);
fprintf('Error de pose: %.2e\n', info.PoseErrorNorm);
fprintf('Iteraciones: %d\n', info.Iterations);

if info.PoseErrorNorm > 1e-3
    warning('La solución no converge: el punto puede estar fuera del espacio de trabajo.');
end
disp('Solución [q1(rad), q2(rad), d3(m), q4(rad)]:');
disp(configSolucion);
fprintf('q1 = %.2f°, q2 = %.2f°, d3 = %.3f m, q4 = %.2f°\n', ...
    rad2deg(configSolucion(1)), rad2deg(configSolucion(2)), ...
    configSolucion(3), rad2deg(configSolucion(4)));


Comprobamos las posiciones y la guiñada (yaw) alcanzadas por el robot con la Transformada en esta configuración del robot.
%% 6. Comprobar con cinemática directa
T = getTransform(robot, configSolucion, 'end_effector');
fprintf('Posición alcanzada: [%.3f %.3f %.3f]\n', T(1:3,4));
fprintf('Yaw alcanzado: %.2f°\n', rad2deg(tform2eul(T, 'ZYX')));

Visualizamos la configuración del robot
%% 7. Visualizar
figure;
show(robot, configSolucion);
hold on;
plot3(posDeseada(1), posDeseada(2), posDeseada(3), 'r*', 'MarkerSize', 12);
title('SCARA - Solución IK');
>> Ejercicio1
--------------------
Robot: (4 bodies)
 Idx            Body Name     Joint Name     Joint Type            Parent Name(Idx)   Children Name(s)
 ---            ---------     ----------     ----------            ----------------   ----------------
   1               link_1        joint_1       revolute                base_link(0)   link_2(2)  
   2               link_2        joint_2       revolute                   link_1(1)   vertical_link(3)  
   3        vertical_link        joint_3      prismatic                   link_2(2)   end_effector(4)  
   4         end_effector        joint_4       revolute            vertical_link(3)   
--------------------

Estado del solver: success
Error de pose: 9.69e-09
Iteraciones: 23

Solución [q1(rad), q2(rad), d3(m), q4(rad)]:
   -0.2519    1.3694   -0.0800   -0.3322

q1 = -14.43°, q2 = 78.46°, d3 = -0.080 m, q4 = -19.03°
Posición alcanzada: [0.400 0.150 0.220]

Yaw alcanzado: 45.00°
Yaw alcanzado: -0.00°
Yaw alcanzado: 0.00°

Solución:
Como resultado tenemos los siguientes datos: tenemos el mecanismo de 4 GDL resuelto, el error es prácticamente nulo (9,69 * 10-9), 
el método necesito 23 iteraciones para encontrar la solución, 
la configuración articular encontrada es q1 = -0,2519 rad, q2 = 78,46º, d3 = -0,08 m, q4 = -19,03º. 
La posición obtenida por la cinemática directa es [x,y,z] = [0,4 ;0,15 ; 0,22]. 
No hay singularidades, no es redundante. La variación de las coordenadas cartesianas del extremo según las articulaciones:

X = L1 cos (q1)+ L2 cos (q1 + q2 ) ,  
Y = L1 sin (q1)+ L2 sin (q1 + q2 ) , 
Z = Z0 – d3

La derivada de X sobre q1: 
δX/δq1=- L1 sin (q1)- L2 sin (q1 + q2 ) 
La derivada de X sobre q2: 
δX/δq2=- L2 sin (q1 + q2 )
La derivada de Y sobre q1: 
δY/δq1=L1 cos (q1)+ L2 cos (q1 + q2 )
La derivada de Y sobre q2: 
δY/δq2= L2 cos (q1 + q2 )

La Jacobiana del mecanismo es: 
J(q)=δX/δq=[(δX/δq1&δX/δq2@δY/δq1&δY/δq2)]=
=[(- L1 sin (q1)- L2 sin (q1 + q2 )     - L2 sin (q1 + q2 )
L1 cos (q1)+ L2 cos (q1 + q2 )           L2 cos (q1 + q2 ))]

El determinante es: 
det (J(q))= L1*L2*sin (q2)
