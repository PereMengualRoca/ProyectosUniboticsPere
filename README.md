# Sistemas Ciberfísicos: ejercicios de Unibotics

Soluciones a dos ejercicios de [JdeRobot Robotics Academy](https://jderobot.github.io/RoboticsAcademy/), programadas en Python y probadas en la plataforma [Unibotics](https://unibotics.org).

| Proyecto | Qué hace | Resultado principal |
|---|---|---|
| 🏎️ [**Follow Line**](FollowLinePere/) | Un Fórmula 1 sigue la línea roja del circuito usando solo su cámara. Compara tres controladores: P, PD y PID. | 2 vueltas en **105.14 s** con PID, un 20 % menos que con P |
| 🚁 [**Rescue People**](RescuePeoplePere/) | Un dron sale de un barco, localiza a los náufragos por su cara y vuelve a aterrizar. | **6 de 6 personas**, con un error medio de 13 cm |

## Contenido

```
.
├── README.md             # esta página
├── FollowLinePere/       # coche: control P, PD y PID
└── RescuePeoplePere/     # dron: búsqueda y reconocimiento de caras
```

Cada carpeta es independiente y tiene su propio README con:

- instrucciones de uso,
- explicación de cómo funciona,
- ejemplos con capturas,
- rendimiento y análisis de los resultados.

## Cómo probarlos

1. Abrir en Unibotics el ejercicio correspondiente: **Follow Line** o **Rescue People**.
2. Copiar en el editor el código del proyecto: `versionP.py`, `versionPD.py` o `versionPID.py` para el coche, y `rescue_people.py` para el dron.
3. Pulsar el botón de ejecución (▶).

Los detalles de cada ejercicio están en el README de su carpeta.
