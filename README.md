# Lupoh
In this repository you can find the code and videos about the article “Lupoh"

funciones del mando de xbox 
Boton A Rest el robot se movera en roll pitch y yaw utilizando y la posicion x,y,z del torso sin quitar el contacto del piso con utilizando las palancas y la cruz del mando.
Boton B trot el robot caminara en el plano xy utilizando las palancas
Boton c permite cambiar la configuracion de las patas << <> >> >< en un ciclo continuo (Falta generar una buena trancision entre estas configuraciones)

el boton de menu del control activa y desactiva la imu simulada
los gatillos bajos del control aumentan o disminullen la distancia de desplazamiento del robot 


Notas del funcinamiento 
se compila con catkin built, utilizando las librerias de cakin tools
Lupoh_ROS_minima 3
packages

communication AK:
Paquete para la coneccion y calibración de los motores. 
No es necesario para la simulacion.

Lupoh_comp_conf2
paquete que incluye los urss del robot, asi como los mundos y los gimnasios utilizados para las pruebas de concepto y validación.

	El launch all_simulation _launch se encarga de correr el inicio de diferentes nodos necesarios para la simulación como la entrada de  joystick. el nodo ramped_joystick que se encarga de convertir la entrada cuadrada del joystick a una señal de tipo rampa para suavizar el impacto electrico y mecanico. 
	se inicializan los parámetros mecánicos del robot los cuales son las longitudes de las cuatro tibias y las cuatro piernas, asi como el largo y ancho del robot. el desplazamiento inicial de los efectores finales de cada pata en x,y y z. dichos parametros son utilizados para la modificacion del modelo simulado y la cinematica del robot de forma automatica.
	se indica si se cuenta con IMU simulada y/o Real y se inicializan los parámetros para la marcha tiempo por paso y proporción entre el tiempo de vuelo y de contacto con el piso.
	lupoh_controller actiba el nodo para el control del robot el cual incluye el control para marcha y orientación al estar parado.
	por ultimo se lanza el nodo que corresponde a la simulación de gazebo y el modelo que deberá ser cargado el cual se encuentra el Lupo.launch. el mundo por defecto es “world/normal.world” y el urdf es LupohCompConf2_(mod).urdf el cual permite realizas las modificaciones de las longitudes de al modelo de firma automática.
	La carpeta config incluye la configuración para los controladores de cada articulación.

Lupoh_controller
	Este paquete incluye el control del robot Lupo. Inversekinematics realiza la cinemática inversa del robot teniendo como entrada la configuracion de las piernas, la posición de los efectores finales de cada pierna y la orientación y desplazamiento del cuerpo principal.
	RobotController incluye los script para el control de trotgait y Rest del robot. asi mismo el scrip RobotControler inicia el nodo y manda los parámetros dados en el launch para la adaptación del robot. Robot_controller_gazebo inicializa los nodos

mpu_data_python es un paquete creado para recibir los datos del giroscopio real (parece que no es la versión final hay que buscar la última y modificar)
