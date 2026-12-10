<div align="center">

# Tempest 2026 — Swerve Drivetrain

### Código do drivetrain swerve do robô Tempest (FRC, temporada 2026 *Rebuilt*) — Time 11932

*Java · WPILib · AdvantageKit · CTRE Phoenix 6 · REV SparkMax*

</div>

---

## 🤖 Sobre

Código do **drivetrain swerve** do robô da temporada 2026 do time **Tempest (11932)**, com:

- **4 módulos swerve** com drive **TalonFX (Kraken)**, steer **SparkMax** e encoder absoluto **CANcoder**
- **Condução field-relative** com botão de redefinir o "para frente" do campo
- **Giro pelo D-pad** (rotação em passos fixos) além do analógico
- Suporte a **controle PS4 e Xbox** no mesmo código — o layout é detectado automaticamente
- **Modo simulação** completo: roda no desktop sem robô nem hardware

## 🏗️ Arquitetura

O projeto segue o padrão de **IO abstrato do AdvantageKit**: a lógica de controle nunca fala com o hardware diretamente — ela fala com interfaces (`GyroIO`, `ModuleIO`), e cada implementação decide se conversa com o robô de verdade ou com a simulação.

```
src/main/java/frc/
├── java_is_undercontrol/swerve/
│   ├── Drive.java                  cinemática, odometria e alertas
│   ├── Module.java                 um módulo swerve (steer + drive)
│   └── io/
│       ├── gyro/
│       │   ├── GyroIO.java         interface
│       │   └── GyroIOPigeon2.java  Pigeon 2 real
│       └── module/
│           ├── ModuleIO.java                interface
│           ├── ModuleIOTalonFXSparkMax.java hardware real (TalonFX + SparkMax + CANcoder)
│           └── ModuleIOSim.java             simulação
└── robot/
    ├── Robot.java / Main.java     ciclo de vida
    ├── RobotContainer.java        comandos, controle do operador
    └── constants/SwerveConstants.java  geometria, IDs CAN e limites
```

### Detalhes que valem destacar

- **Fallback do giro**: se o Pigeon 2 cair, um `Alert` avisa no dashboard e o rumo passa a ser estimado pelas rodas (`SwerveDriveOdometry` continua funcionando).
- **Segurança**: os módulos só aceitam setpoints quando calibrados (`modulesReady`) e o drive para quando o robô está desligado.
- **`ChassisSpeeds.discretize`** evita o efeito de "teleporte" em mudanças rápidas de setpoint.
- **Limite de rotação do steer** com proporcional em `V/radiano` e capping de tensão por módulo.

## 🧪 Testes

Três classes de teste com **JUnit 5 + DriverStationSim** — dá para validar o código do robô no desktop, sem hardware:

| Teste | O que cobre |
|---|---|
| `RobotContainerDriveTest` | Comportamento do teleop: field-relative, D-pad, reset de heading (PS4 e Xbox parametrizados) |
| `DriveDashboardTest` | Publicação de dados e comportamento do dashboard |
| `ModuleIOSimTest` | Módulo em simulação: setpoints, inversão e leituras |

```bash
./gradlew test          # roda a suíte
./gradlew spotlessCheck # verifica formatação (também roda no CI)
```

## 🚀 Rodar

Requer [WPILib 2026](https://docs.wpilib.org/en/stable/) e JDK 17.

```bash
./gradlew build         # compila e roda os testes
./gradlew simulateJava  # simulação desktop
```

Para deploy no robô: WPILib VS Code Extension → **Deploy** (ou `./gradlew deploy` com o roboRIO no mesmo rede).

## 📊 Telemetria

O projeto usa **AdvantageKit** para log estruturado — todas as leituras dos sensores e setpoints vão para o log e podem ser inspecionados no **AdvantageScope** (os layouts de tela ficam em `advantage_scope_layouts/`).

## 📁 Estrutura do repositório

```
.github/workflows/   CI (Spotless em cada push)
src/main/            código do robô
src/test/            testes JUnit
vendordeps/          AdvantageKit, Phoenix 6, REVLib, WPILib Commands
advantage_scope_layouts/  layouts do AdvantageScope
```

## 🙏 Créditos

Baseado no template de swerve da **FRC 6328 (Mechanical Advantage)** — [AdvantageKit](https://github.com/Mechanical-Advantage/AdvantageKit) — licença **GPL v3**. Os headers de copyright originais estão preservados em todos os arquivos derivados.

Desenvolvido pelo **Time 11932 (Tempest)** · Temporada FRC 2026 *Rebuilt*.
