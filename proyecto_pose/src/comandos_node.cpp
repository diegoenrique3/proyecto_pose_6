#include <ros/ros.h>

#include <proyecto_pose/Comando.h>
#include <proyecto_pose/Resultado.h>

// Publisher globales
ros::Publisher pub_comandos;
ros::Publisher pub_resultados;

// Callback para recibir mensajes
void telecomCallback(const proyecto_pose::Comando::ConstPtr& msg)
{
    pub_comandos.publish(*msg);
}

// Callback para recibir el feedback de movimiento del Kinova
// y para publicarlo. El rosbridge ya se encarga de transformalo en JSON
void movimientoCallback(const proyecto_pose::Resultado::ConstPtr& msg) 
{
    pub_resultados.publish(*msg);
}

int main(int argc, char** argv){
    ros::init(argc, argv, "comandos_node");
    ros::NodeHandle nh;

    // Publica hacia /comandos
    pub_comandos = nh.advertise<proyecto_pose::Comando>("/comandos_kinova", 10);
    // Publica hacia /tele_L3
    pub_resultados = nh.advertise<proyecto_pose::Resultado>("/tele_L3", 10);

    // Se suscribe a /tele_L1 (desde la laptop con WSL1 via rosbridge)
    ros::Subscriber sub = nh.subscribe("/tele_L1", 10, telecomCallback);
    // Suscripción a feedback de movimiento del pose_client
    ros::Subscriber resultado_sub = nh.subscribe("/feedback_mov", 10, movimientoCallback);
    
    ROS_INFO("Nodo comandos_node listo. Escuchando en /tele_comandos.");

    ros::spin();
    return 0;
}