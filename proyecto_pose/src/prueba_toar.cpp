/*#include <ros/ros.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Twist.h>

// Callback para /toar/test
void testCallback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO_STREAM("[/toar/test] Mensaje recibido: " << msg->data);
}

// Callback para /toar/velocity
void velocityCallback(const geometry_msgs::Twist::ConstPtr& msg)
{
    ROS_INFO_STREAM("[/toar/velocity] Velocidad recibida: "
                    << "linear=(" << msg->linear.x << ", "
                                   << msg->linear.y << ", "
                                   << msg->linear.z << ") "
                    << "angular=(" << msg->angular.x << ", "
                                   << msg->angular.y << ", "
                                   << msg->angular.z << ")");
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "suscriptor_toar");
    ros::NodeHandle nh;

    // Suscribirse a los tópicos (aunque no existan aún)
    ros::Subscriber sub_test = nh.subscribe("/toar/test", 10, testCallback);
    ros::Subscriber sub_velocity = nh.subscribe("/toar/velocity", 10, velocityCallback);

    ROS_INFO("Nodo suscriptor listo. Esperando mensajes en /toar/test y /toar/velocity...");

    // Procesa callbacks continuamente
    ros::spin();

    return 0;
}*/

#include <websocketpp/config/asio_no_tls_client.hpp>
#include <websocketpp/client.hpp>
#include <iostream>
#include <sstream>

typedef websocketpp::client<websocketpp::config::asio_client> client;

int main() {
    client c;
    std::string uri = "ws://10.100.183.203:9090";

    c.init_asio();
    websocketpp::lib::error_code ec;
    client::connection_ptr con = c.get_connection(uri, ec);
    if (ec) {
        std::cout << "Error: " << ec.message() << std::endl;
        return 1;
    }
    c.connect(con);

    // Advertise
    std::string advertise = R"({
        "op": "advertise",
        "topic": "/tele_comandos",
        "type": "proyecto_pose/Comando"
    })";
    con->send(advertise);

    // Bucle interactivo
    while (true) {
        int opcion;
        double var1, var2, var3, tiempo;

        std::cout << "Seleccione la opción de control:" << std::endl;
        std::cout << "1: Control de posición x y z" << std::endl;
        std::cout << "2: Control de orientaciones roll pitch yaw" << std::endl;
        std::cout << "3: Control de velocidades lineales x y z & tiempo" << std::endl;
        std::cout << "4: Control de velocidades angulares roll pitch yaw & tiempo" << std::endl;
        std::cin >> opcion;

        std::cout << "Ingrese var1 var2 var3 tiempo:" << std::endl;
        std::cin >> var1 >> var2 >> var3 >> tiempo;

        std::ostringstream oss;
        oss << "{ \"op\": \"publish\", \"topic\": \"/tele_comandos\", \"msg\": {"
            << "\"opcion\": " << opcion << ", "
            << "\"var1\": " << var1 << ", "
            << "\"var2\": " << var2 << ", "
            << "\"var3\": " << var3 << ", "
            << "\"tiempo\": " << tiempo << " } }";

        con->send(oss.str());
        std::cout << "Publicado en /tele_comandos" << std::endl;

        // Procesa eventos pendientes del cliente
        c.poll();
    }

    return 0;
}
