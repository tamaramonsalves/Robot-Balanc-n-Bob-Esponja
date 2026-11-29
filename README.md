# 🧽 Robot Auto-Balancín "Bob Esponja"

![Curso](https://img.shields.io/badge/Curso-ME4250_Mecatr%C3%B3nica_2026--2-blue?style=for-the-badge)
![Universidad](https://img.shields.io/badge/FCFM-Universidad_de_Chile-red?style=for-the-badge)


---

## 👥 Integrantes del Equipo
* **Pasqual Mayans**
* **Karla Orellana**
* **Tamara Monsalves**
* **Barnabas Balz**

**Institución:** Facultad de Ciencias Físicas y Matemáticas (FCFM) — Universidad de Chile  
**Asignatura:** ME4250 Mecatrónica (Laboratorio de Mecatrónica y Robótica — LEMUR, DIMEC)  
**Semestre:** 2026-2

---

## 🖼️ Registro Visual del Prototipo

<p align="center">
  <!-- Reemplaza la ruta por la ubicación real de la foto en tu repositorio -->
  <img src="./imagenes/prototipo_final.jpg" alt="Prototipo final - Robot Auto-Balancín Bob Esponja" width="420"/>
  <br>
  <i>Figura 1: Prototipo final — Robot Auto-Balancín Bob Esponja.</i>
</p>

---

## 📋 Índice
1. [Descripción del Proyecto](#-descripción-del-proyecto)
2. [Objetivos](#-objetivos)
3. [Estructura del Repositorio](#-estructura-del-repositorio)
4. [Diseño, Fabricación y Componentes](#-diseño-fabricación-y-componentes)
5. [Arquitectura del Sistema y Control](#-arquitectura-del-sistema-y-control)
6. [Resultados y Discusión](#-resultados-y-discusión)
7. [Conclusiones](#-conclusiones)
8. [Referencias](#-referencias)

---

## 📖 Descripción del Proyecto
El proyecto consiste en el diseño, fabricación e implementación de un **robot auto-balancín de dos ruedas** inspirado estéticamente en **Bob Esponja**. 

Basado en el principio dinámico de un péndulo invertido móvil, el sistema utiliza una unidad de medición inercial **MPU9255** para estimar continuamente el ángulo de inclinación mediante fusión sensorial (acelerómetro y giroscopio con filtrado complementario), y un controlador **PD con realimentación de velocidad ($K_v$)** ejecutado en un **Arduino Uno** para actuar sobre dos motores DC a través de un puente H **L298N**. El desarrollo integró diseño CAD, manufactura digital, electrónica, procesamiento de sensores y control en lazo cerrado, buscando mantener la verticalidad y recuperar el equilibrio frente a perturbaciones externas.

---

## 🎯 Objetivos
* **Diseñar y fabricar** un robot de dos ruedas capaz de autoequilibrarse integrando estructura mecánica y estética.
* **Estimar la inclinación** en tiempo real mediante acelerómetro y giroscopio (IMU MPU9255) con filtrado complementario.
* **Implementar un controlador en lazo cerrado** para accionar los motores DC en función del error angular y de velocidad.
* **Validar experimentalmente** la estabilidad y respuesta transitoria del robot frente a perturbaciones (empujones suaves y fuertes).

---

## 🗂️ Estructura del Repositorio

| Carpeta | Contenido |
| :--- | :--- |
| 💻 **[`codigo/`](./codigo)** | Firmware en Arduino/C++ con filtrado complementario, compensación de zona muerta y lazo de control $PD + K_v$. |
| 📐 **[`cad/`](./cad)** | Modelos 3D paramétricos y archivos de fabricación para corte láser e impresión 3D. |
| 🔌 **[`diagramas/`](./diagramas)** | Esquemas eléctricos de conexión y diagrama de bloques del sistema de control. |
| 📊 **[`presentaciones/`](./presentaciones)** | Presentaciones de avance, póster final y material de defensa del curso. |
| 🖼️ **[`imagenes/`](./imagenes)** | Fotografías del montaje, pruebas experimentales y gráficas de respuesta del sistema. |
| 📹 **[`videos/`](./videos)** | Registros audiovisuales de funcionamiento y pruebas de recuperación ante perturbaciones. |

---

## 🛠️ Diseño, Fabricación y Componentes
El prototipo pasó del modelado CAD a su construcción física combinando manufactura sustractiva y aditiva para alojar la electrónica y conservar la identidad visual del personaje:

| Subsistema | Elemento / Material | Detalle |
| :--- | :--- | :--- |
| **Estructura** | MDF | Chasis principal fabricado mediante corte láser. |
| **Piezas y Estética** | PLA / TPU | Componentes impresos en 3D para soporte mecánico, ruedas/neumáticos y detalles estéticos. |
| **Microcontrolador** | Arduino Uno | Procesamiento de sensores y ejecución del lazo de control en tiempo real. |
| **Sensor Inercial** | IMU MPU9255 | Medición de aceleración lineal y velocidad angular para estimación de inclinación. |
| **Potencia y Actuación** | Driver L298N + 2 Motores DC | Puente H para control de sentido de giro y velocidad mediante señales PWM. |
| **Alimentación** | Batería | Suministro energético autónomo para etapa de potencia y control. |

---

## ⚙️ Arquitectura del Sistema y Control

### Flujo de Señales
```mermaid
flowchart LR
    A[IMU MPU9255] --> B[Filtro Complementario]
    B --> C["Controlador PD + Kv"]
    C --> D[Señal PWM]
    D --> E[Driver L298N]
    E --> F[Motores DC]
    F --> G[Dinámica del Robot]
    G -.-> A
