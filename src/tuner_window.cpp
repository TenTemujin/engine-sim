#include "../include/tuner_window.h"

#include "../include/piston_engine_simulator.h"
#include "../include/units.h"
#include "../include/utilities.h"

#include "imgui.h"
#include "implot.h"
#include "backends/imgui_impl_dx11.h"
#include "backends/imgui_impl_win32.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#include <d3d11.h>
#include <dxgi.h>

#undef near
#undef far
#undef min
#undef max

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <vector>

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND window, UINT message, WPARAM w, LPARAM l);

namespace {
    constexpr double Horsepower = 735.49875;    // W, metric
    constexpr double KgfM = 9.80665;            // Nm

    constexpr ImU32 rgb(int r, int g, int b, int a = 255) { return IM_COL32(r, g, b, a); }

    constexpr ImU32 Ink = rgb(225, 228, 232), Faint = rgb(140, 146, 154), Panel = rgb(24, 26, 30);
    constexpr ImU32 Line = rgb(62, 67, 75), Accent = rgb(214, 40, 44), Live = rgb(255, 214, 0);
    constexpr ImU32 LedGreen = rgb(70, 240, 90), LedRed = rgb(255, 62, 52), LedOff = rgb(28, 40, 30);

    ImVec4 color(ImU32 c) { return ImGui::ColorConvertU32ToFloat4(c); }

    // ---- What the interface shows of the control unit

    using Settings = Ecu::Settings;
    enum class Axis { Speed, Throttle, EngineTemperature, AirTemperature, Voltage, Cylinder, Gear, Time };
    struct AxisInfo { const char *name; const char *format; double (*live)(const Ecu::Channels &); };
    const AxisInfo Axes[] = {
        { "RPM", "%.0f", [](const Ecu::Channels &c) { return c.speed; } },
        { "TPS (%)", "%.0f", [](const Ecu::Channels &c) { return c.throttle; } },
        { "Temp. motor (°C)", "%.0f", [](const Ecu::Channels &c) { return c.engineTemperature; } },
        { "Temp. ar (°C)", "%.0f", [](const Ecu::Channels &c) { return c.airTemperature; } },
        { "Bateria (V)", "%.1f", [](const Ecu::Channels &c) { return c.battery; } },
        { "Cilindro", "%.0f", [](const Ecu::Channels &) { return -1.0; } },
        { "Marcha", "%.0f", [](const Ecu::Channels &c) { return c.gear + 1.0; } },
        { "Tempo (s)", "%.1f", [](const Ecu::Channels &c) { return c.launchTime; } }
    };

    enum class Kind { Plain, Pressure, Lambda, Pulse };     // how the unit can be chosen
    struct Field {
        const char *label = "", *unit = "", *format = "%.0f";
        double step = 1, scale = 1;         // shown = scale * value
        double Settings::*number = nullptr;
        bool Settings::*flag = nullptr;
        EcuTable Settings::*table = nullptr;
        int Settings::*choice = nullptr;
        std::vector<const char *> choices;
        Axis axis = Axis::Speed;
        Kind kind = Kind::Plain;
    };
    Field number(const char *label, double Settings::*value, const char *unit, double step, const char *format,
        double scale = 1, Kind kind = Kind::Plain)
    {
        Field f;
        f.label = label; f.number = value; f.unit = unit; f.step = step; f.format = format; f.scale = scale; f.kind = kind;
        return f;
    }
    Field flag(const char *label, bool Settings::*value) {
        Field f;
        f.label = label; f.flag = value;
        return f;
    }
    Field table(const char *label, EcuTable Settings::*value, const char *unit, double step, const char *format,
        Axis axis = Axis::Speed, Kind kind = Kind::Plain)
    {
        Field f;
        f.label = label; f.table = value; f.unit = unit; f.step = step; f.format = format; f.axis = axis; f.kind = kind;
        return f;
    }
    Field choice(const char *label, int Settings::*value, std::vector<const char *> names) {
        Field f;
        f.label = label; f.choice = value; f.choices = std::move(names);
        return f;
    }

    struct Group { const char *name; ImU32 color; bool lightTitle; };
    const Group Groups[] = {
        { "Mapas de combustível", rgb(31, 172, 220), true },
        { "Mapas de ignição", rgb(238, 194, 0), true },
        { "Outras funções", rgb(24, 154, 0), true },
        { "Funções de arrancada", rgb(178, 0, 0), true },
        { "Configuração do motor", rgb(218, 90, 0), true },
        { "Sensores e calibração", rgb(218, 32, 24), true },
        { "Configuração de alertas", rgb(94, 102, 170), true },
        { "Configuração da interface", rgb(84, 180, 130), true },
        { "Painel de diagnóstico", rgb(60, 160, 0), true }
    };
    constexpr int DiagnosticGroup = 8;
    constexpr ImU32 Maroon = rgb(166, 52, 58), Sheet = rgb(220, 220, 220), Box = rgb(240, 240, 240);

    enum class Extra { None, FuelMode, Learning, Correction, Diagnostic, Engine, Temperature, Alerts, ClosedLoop, Injectors, Knock, Units };
    struct Page {
        int group;
        const char *name, *help;
        std::vector<Field> fields;
        bool (*available)(const Ecu &) = nullptr;
        Extra extra = Extra::None;
    };

    const std::vector<Page> &pages() {
        using S = Settings;
        const auto injected = [](const Ecu &e) { return e.hasInjection(); };
        const auto charged = [](const Ecu &e) { return e.hasCharger(); };
        static const std::vector<Page> list = {
            // ---- Fuel
            { 0, "Mapa principal de injeção", "Tempo de abertura dos bicos por rotação e pressão do coletor, já com o tempo morto.\n\n"
                "Comanda o motor no modo \"Mapa em ms\". No modo automático a ECU calcula a injeção pelo ar que entra e segue o alvo da sonda.\n\n"
                "Para montar o mapa: rode no automático em várias rotações e cargas e use \"Preencher com o aprendido\". "
                "A marca no canto mostra as células já vistas.",
                { table("Mapa principal", &S::fuel, "ms", 0.01, "%.3f", Axis::Speed, Kind::Pulse) }, injected, Extra::FuelMode },
            { 0, "Correção geral de injeção", "Soma ou tira uma porcentagem em todo o mapa. O tempo morto do bico não entra na conta.",
                { number("Correção geral", &S::fuelTrim, "%", 0.5, "%.1f") }, injected },
            { 0, "Correção por rotação", "Porcentagem por rotação. O maior consumo fica perto do torque máximo.",
                { table("Correção", &S::fuelSpeed, "%", 0.5, "%.1f") }, injected },
            { 0, "Malha fechada de sonda", "Mistura desejada por rotação e pressão. 1,00 é a mistura ideal, abaixo é rica.\n\n"
                "No modo automático este é o alvo da injeção. No modo mapa a sonda corrige o tempo até chegar nele. "
                "Com o autoaprendizado a correção é gravada nas células por onde o motor passa.",
                { table("Alvo da sonda", &S::lambda, "", 0.01, "%.2f", Axis::Speed, Kind::Lambda),
                  flag("Malha fechada (modo mapa)", &S::closedLoop), flag("Autoaprendizado", &S::selfLearning),
                  number("Correção máxima", &S::closedLoopRange, "%", 1, "%.0f") }, injected, Extra::ClosedLoop },
            { 0, "Injeção de lenta por TPS", "Com o pedal solto o mapa usa esta linha, só por rotação. Ajuda quando a pressão do coletor oscila na lenta, "
                "como em motor de comando bravo. Vale no modo mapa.",
                { flag("Injeção de lenta por TPS", &S::idleFuelOn), table("Tempo de injeção", &S::idleFuel, "ms", 0.01, "%.3f", Axis::Speed, Kind::Pulse) }, injected },
            { 0, "Injeção rápida e decay", "Ao abrir a borboleta rápido, parte do combustível molha a parede do duto e chega atrasada. A injeção rápida cobre essa falta.",
                { number("Aumento máximo", &S::accelFuel, "%", 1, "%.0f"), number("Decaimento", &S::accelTime, "s", 0.05, "%.2f"),
                  number("Redução ao fechar", &S::decayFuel, "%", 1, "%.0f") }, injected },
            { 0, "Correção por temperatura do motor", "Motor frio não evapora todo o combustível: parte vai para o óleo. Por isso precisa de mais injeção até esquentar.",
                { table("Correção", &S::fuelEngineTemperature, "%", 0.5, "%.1f", Axis::EngineTemperature) }, injected },
            { 0, "Correção por temperatura do ar", "Ar quente é menos denso e pede menos combustível. Vale no modo mapa: no automático o ar já é conhecido.",
                { table("Correção", &S::fuelAirTemperature, "%", 0.5, "%.1f", Axis::AirTemperature) }, injected },
            { 0, "Correção por tensão da bateria", "Tempo morto do bico: com tensão baixa ele demora mais para abrir. Se a tabela não bater com o bico, a mistura muda junto com a bateria.",
                { table("Tempo morto", &S::deadTime, "ms", 0.01, "%.2f", Axis::Voltage) }, injected },
            { 0, "Correção por TPS", "Porcentagem por abertura da borboleta.",
                { table("Correção", &S::fuelThrottle, "%", 0.5, "%.1f", Axis::Throttle) }, injected },
            { 0, "Primeiro pulso de injeção", "Um jato ao ligar a ignição, com o motor parado, para molhar o coletor antes da partida.",
                { number("Primeiro pulso", &S::primePulse, "ms", 0.5, "%.1f") }, injected },
            { 0, "Partida do motor", "Combustível a mais enquanto o motor de arranque gira, por temperatura do motor.",
                { table("Aumento na partida", &S::crankFuel, "%", 1, "%.0f", Axis::EngineTemperature) }, injected },
            { 0, "Enriquecimento pós-partida", "Some aos poucos depois que o motor pega.",
                { number("Enriquecimento", &S::postStartFuel, "%", 1, "%.0f"), number("Duração", &S::postStartTime, "s", 0.5, "%.1f") }, injected },
            { 0, "Correção individual por cilindro", "Corrige a mistura de cada cilindro, para compensar coletor desigual.",
                { table("Correção", &S::fuelCylinder, "%", 0.5, "%.1f", Axis::Cylinder) }, injected },
            { 0, "Correção por marcha", "Porcentagem por marcha engatada.",
                { table("Correção", &S::fuelGear, "%", 0.5, "%.1f", Axis::Gear) }, injected },
            { 0, "Correção na troca de marcha", "Combustível a mais logo depois da troca.",
                { number("Correção", &S::shiftFuel, "%", 1, "%.0f"), number("Duração", &S::shiftFuelTime, "ms", 10, "%.0f", 1000) }, injected },
            { 0, "Ângulo de fase da injeção", "Quantos graus depois do fechamento da válvula de admissão o bico abre. Zero dá todo o tempo para o combustível evaporar no duto quente.",
                { table("Ângulo", &S::injectionAngle, "°", 5, "%.0f") }, injected },
            // ---- Ignition
            { 1, "Mapa principal de ignição", "Avanço em graus antes do ponto morto superior.\n\nMais ponto rende mais até certo limite. Depois o torque cai e "
                "aparece detonação, que depende da octanagem, da pressão e da temperatura do ar.",
                { table("Mapa principal", &S::ignition, "°", 0.25, "%.2f") } },
            { 1, "Correção geral de ignição", "Soma ou tira graus em todo o mapa.", { number("Correção geral", &S::ignitionTrim, "°", 0.5, "%.1f") } },
            { 1, "Correção por TPS", "Graus por abertura da borboleta.", { table("Correção", &S::ignitionThrottle, "°", 0.5, "%.1f", Axis::Throttle) } },
            { 1, "Correção por temperatura do motor", "Motor frio aceita mais ponto. Quente demais, o ponto é retirado para proteger.",
                { table("Correção", &S::ignitionEngineTemperature, "°", 0.5, "%.1f", Axis::EngineTemperature) } },
            { 1, "Correção por temperatura do ar", "Ar quente detona mais cedo.", { table("Correção", &S::ignitionAirTemperature, "°", 0.5, "%.1f", Axis::AirTemperature) } },
            { 1, "Correção individual por cilindro", "Graus a mais ou a menos em cada cilindro.", { table("Correção", &S::ignitionCylinder, "°", 0.5, "%.1f", Axis::Cylinder) } },
            { 1, "Limites do ponto", "O mapa com todas as correções nunca sai desta faixa. Two-step e partida têm ponto próprio.",
                { number("Ponto mínimo", &S::ignitionLowest, "°", 1, "%.0f"), number("Ponto máximo", &S::ignitionHighest, "°", 1, "%.0f") } },
            { 1, "Partida do motor", "Ponto fixo enquanto o motor de arranque gira.", { number("Ponto na partida", &S::crankIgnition, "°", 1, "%.0f") } },
            { 1, "Correção por marcha", "Graus por marcha engatada.", { table("Correção", &S::ignitionGear, "°", 0.5, "%.1f", Axis::Gear) } },
            { 1, "Correção na troca de marcha", "Atrasa o ponto logo depois da troca para aliviar o câmbio.",
                { number("Atraso", &S::shiftRetard, "°", 1, "%.0f"), number("Duração", &S::shiftRetardTime, "ms", 10, "%.0f", 1000) } },
            { 1, "Controle de detonação", "Cada batida tira 1 grau, que volta devagar. Desligado, o motor continua batendo.",
                { flag("Controle de detonação", &S::knockControl) }, nullptr, Extra::Knock },
            // ---- Other functions
            { 2, "Controle de marcha lenta", "A ECU segura a rotação com ar e ponto. Motor frio pede lenta mais alta.",
                { number("Rotação alvo", &S::idleSpeed, "rpm", 50, "%.0f"), table("Acréscimo por temperatura", &S::idleTemperature, "rpm", 10, "%.0f", Axis::EngineTemperature) } },
            { 2, "Corte na desaceleração", "Corta o combustível com o pedal solto acima desta rotação. Os pipocos aparecem quando alguns ciclos ainda recebem combustível com ponto muito atrasado.",
                { flag("Corte na desaceleração", &S::overrunCut), number("Cortar acima de", &S::overrunSpeed, "rpm", 100, "%.0f"),
                  number("Atraso do corte", &S::overrunDelay, "s", 0.1, "%.1f"), number("Pipocos no escape", &S::burble, "% dos ciclos", 5, "%.0f", 100) }, injected },
            { 2, "Limitador de rotação", "Corte por combustível é suave e limpo, indicado para aspirado. Corte por ignição é o mais eficiente em motor forte e estoura no escape.",
                { number("Rotação máxima", &S::revLimit, "rpm", 100, "%.0f"),
                  choice("Tipo de corte", &S::limiter, { "Combustível suave", "Combustível total", "Ignição total", "Ignição rotativa", "Atraso de ponto e rotativa" }),
                  flag("Tabela por temperatura do motor", &S::revLimitByTemperature),
                  table("Limite por temperatura", &S::revLimitTemperature, "rpm", 100, "%.0f", Axis::EngineTemperature) } },
            { 2, "Shift light", "Avisa a hora de trocar de marcha nas luzes do painel.",
                { number("Rotação", &S::shiftLight, "rpm", 50, "%.0f"), flag("Uma rotação por marcha", &S::shiftLightByGear),
                  table("Rotação por marcha", &S::shiftLightGear, "rpm", 50, "%.0f", Axis::Gear) } },
            { 2, "Eletroventiladores", "Ligam e desligam pela temperatura do motor.",
                { number("Ventilador 1 liga em", &S::fan1On, "°C", 1, "%.0f"), number("Ventilador 1 desliga em", &S::fan1Off, "°C", 1, "%.0f"),
                  number("Ventilador 2 liga em", &S::fan2On, "°C", 1, "%.0f"), number("Ventilador 2 desliga em", &S::fan2Off, "°C", 1, "%.0f"),
                  number("Combustível com ventilador", &S::fanFuel, "%", 1, "%.0f") }, nullptr, Extra::Temperature },
            { 2, "Ar-condicionado", "O compressor pesa no virabrequim. A lenta sobe para compensar.",
                { flag("Ar-condicionado ligado", &S::airConditioning), number("Acréscimo na lenta", &S::airConditioningIdle, "rpm", 10, "%.0f"),
                  number("Combustível", &S::airConditioningFuel, "%", 1, "%.0f") } },
            { 2, "Controle de comando", "Rotação de troca do perfil do comando.", { number("Troca de perfil", &S::camSwitchSpeed, "rpm", 100, "%.0f") },
                [](const Ecu &e) { return e.hasCamSwitch(); } },
            { 2, "Comando variável", "Fase em graus do virabrequim. Positivo adianta.",
                { table("Admissão", &S::intakeCam, "°", 1, "%.0f"), table("Escape", &S::exhaustCam, "°", 1, "%.0f") },
                [](const Ecu &e) { return e.hasPhasers(); } },
            { 2, "Nitro progressivo", "Sistema molhado: o bico de cada duto leva o nitro e o combustível dele. A tabela dosa por rotação.",
                { flag("Nitro", &S::nitrous), number("Potência do kit", &S::nitrousPower, "cv", 10, "%.0f"),
                  number("Ligar acima de", &S::nitrousFrom, "rpm", 100, "%.0f"), number("Desligar acima de", &S::nitrousTo, "rpm", 100, "%.0f"),
                  number("TPS mínimo", &S::nitrousThrottle, "%", 5, "%.0f"), number("Combustível a mais", &S::nitrousFuel, "%", 1, "%.0f"),
                  number("Atraso do ponto", &S::nitrousRetard, "°", 1, "%.0f"), table("Dosagem por rotação", &S::nitrousDuty, "%", 5, "%.0f") } },
            { 2, "Controle de pressão (wastegate)", "Pressão acima do ambiente. A wastegate segue o alvo. A tabela por tempo começa quando o two-step é solto.",
                { table("Alvo por rotação", &S::boost, "bar", 0.05, "%.2f", Axis::Speed, Kind::Pressure),
                  flag("Usar alvo por marcha", &S::boostByGear), table("Alvo por marcha", &S::boostGear, "bar", 0.05, "%.2f", Axis::Gear, Kind::Pressure),
                  flag("Usar alvo por tempo", &S::boostByTime), table("Alvo por tempo", &S::boostTime, "bar", 0.05, "%.2f", Axis::Time, Kind::Pressure),
                  number("Corte por sobrepressão (0 desliga)", &S::boostCut, "bar", 0.05, "%.2f", 1, Kind::Pressure) }, charged },
            { 2, "Troca de marcha (power shift)", "Corta a ignição por um instante quando a marcha muda, para trocar com o pé no fundo.",
                { number("Tempo de corte", &S::shiftCut, "ms", 10, "%.0f", 1000) } },
            // ---- Drag race
            { 3, "Modo burnout", "Troca o limitador por outro para esquentar os pneus. O botão fica no painel de baixo.",
                { number("Limitador do burnout", &S::burnoutSpeed, "rpm", 100, "%.0f") } },
            { 3, "3-step (encher turbina)", "Com o botão do two-step apertado, segura o motor nestes valores até a pressão chegar. Aí o two-step assume.",
                { flag("3-step", &S::threeStep), number("Ativo até a pressão", &S::spoolBoost, "bar", 0.05, "%.2f", 1, Kind::Pressure),
                  number("Rotação de corte", &S::spoolSpeed, "rpm", 100, "%.0f"), number("Ponto", &S::spoolIgnition, "°", 1, "%.0f"),
                  number("Enriquecimento", &S::spoolFuel, "%", 1, "%.0f") }, charged },
            { 3, "2-step (corte de arrancada)", "Segura a rotação na largada com corte de ignição, ponto atrasado e mistura rica. As funções por tempo começam quando o botão é solto.",
                { flag("2-step", &S::twoStep), number("Rotação de corte", &S::launchSpeed, "rpm", 100, "%.0f"),
                  flag("Ponto fixo (senão usa o mapa)", &S::launchFixed), number("Ponto", &S::launchIgnition, "°", 1, "%.0f"),
                  number("Enriquecimento", &S::launchFuel, "%", 1, "%.0f"), number("Pressão no 2-step (0 = normal)", &S::launchBoost, "bar", 0.05, "%.2f", 1, Kind::Pressure),
                  number("Bloquear acima de (0 = nunca)", &S::launchBlock, "rpm", 100, "%.0f") } },
            { 3, "Corte de rotação por tempo", "Limite de rotação depois da largada, para o pneu não patinar.",
                { flag("Corte por tempo", &S::launchLimitOn), table("Rotação máxima", &S::launchLimit, "rpm", 100, "%.0f", Axis::Time) } },
            { 3, "Enriquecimento por tempo", "Combustível a mais depois da largada.",
                { flag("Enriquecimento por tempo", &S::launchFuelOn), table("Enriquecimento", &S::launchFuelTime, "%", 1, "%.0f", Axis::Time) }, injected },
            { 3, "Atraso de ponto por tempo", "Tira ponto depois da largada para segurar a potência.",
                { flag("Atraso por tempo", &S::launchRetardOn), table("Atraso", &S::launchRetardTime, "°", 1, "%.0f", Axis::Time) } },
            // ---- Engine
            { 4, "Dados do motor", "Vêm do script do motor carregado.", {}, nullptr, Extra::Engine },
            { 4, "Opções do mapa", "Automático: a ECU conhece o ar que entra e o mapa diz a mistura. Mapa em ms: o tempo de injeção vem direto da tabela, como numa ECU programável.",
                {}, injected, Extra::FuelMode },
            { 4, "Bicos injetores", "No modo mapa, trocar o bico muda a mistura, como no motor real: o mapa precisa ser refeito.",
                { number("Vazão de cada bico", &S::injectorFlow, "cc/min", 10, "%.0f") }, injected, Extra::Injectors },
            // ---- Sensors
            { 8, "Painel de diagnóstico", "Tudo o que a ECU lê e comanda agora.", {}, nullptr, Extra::Diagnostic },
            { 5, "Correção pela sonda (datalogger)", "Diferença média entre a sonda e o alvo em cada célula, tirada do datalogger. Aplicar corrige o mapa em ms.",
                {}, injected, Extra::Correction },
            { 5, "Temperatura do motor", "O motor começa quente. Aqui dá para esfriar e ver a partida a frio, o aquecimento e as correções trabalhando.", {}, nullptr, Extra::Temperature },
            { 7, "Unidades de medida", "Só mudam o que aparece na tela.", {}, nullptr, Extra::Units },
            // ---- Alerts
            { 6, "Alertas e modo seguro", "O que a ECU faz quando algo sai do limite. O modo seguro limita a rotação até os alertas serem limpos.",
                { choice("Ação", &S::alertAction, { "Só avisar", "Modo seguro", "Desligar o motor" }), number("Rotação no modo seguro", &S::safeSpeed, "rpm", 100, "%.0f"),
                  flag("Excesso de rotação", &S::alertSpeedOn), number("Acima de ", &S::alertSpeed, "rpm", 100, "%.0f"),
                  flag("Excesso de pressão", &S::alertBoostOn), number("Acima de  ", &S::alertBoost, "bar", 0.05, "%.2f", 1, Kind::Pressure),
                  flag("Temperatura do motor", &S::alertTemperatureOn), number("Acima de   ", &S::alertTemperature, "°C", 1, "%.0f"),
                  flag("Abertura dos bicos", &S::alertDutyOn), number("Acima de    ", &S::alertDuty, "%", 1, "%.0f"),
                  flag("Mistura pobre em plena carga", &S::alertLeanOn), number("Acima de     ", &S::alertLean, "", 0.01, "%.2f", 1, Kind::Lambda),
                  flag("Detonação", &S::alertKnockOn), number("Mais que", &S::alertKnock, "° retirados", 0.5, "%.1f") }, nullptr, Extra::Alerts }
        };
        return list;
    }

    const char *ModeNames[] = { "Ignição desligada", "Motor parado", "Partida", "Marcha lenta", "Carga parcial", "Plena carga",
        "Desaceleração", "Limitador", "2-step", "3-step", "Burnout" };
    const char *AlertNames[] = { "Excesso de rotação", "Excesso de pressão", "Temperatura do motor", "Abertura dos bicos",
        "Mistura pobre", "Detonação" };

    // Seven segments, a point sits in the corner of its digit
    void drawDigits(ImDrawList *draw, ImVec2 right, float height, const char *text, ImU32 lit) {
        static const unsigned char codes[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F };
        const float w = 0.5f * height, gap = 0.3f * height, t = 0.11f * height;
        int digits = 0;
        for (const char *c = text; *c; ++c) digits += (*c != '.' && *c != ',');
        float x = right.x - digits * (w + gap) + gap;
        for (const char *c = text; *c; ++c) {
            if (*c == '.' || *c == ',') {
                const float r = std::max(t * 0.75f, 1.6f);
                draw->AddRectFilled({ x - gap / 2 - r, right.y + height - r }, { x - gap / 2 + r, right.y + height + r }, lit);
                continue;
            }
            unsigned char code = 0;
            if (*c >= '0' && *c <= '9') code = codes[*c - '0'];
            else if (*c == '-') code = 0x40;
            const float y = right.y, m = y + height / 2, b = y + height;
            const auto bar = [&](int bit, float x0, float y0, float x1, float y1) {
                if (code & (1 << bit)) draw->AddLine({ x0, y0 }, { x1, y1 }, lit, t);
            };
            const float s = 0.08f * height;
            bar(0, x + s, y, x + w - s, y); bar(1, x + w, y + s, x + w, m - s); bar(2, x + w, m + s, x + w, b - s);
            bar(3, x + s, b, x + w - s, b); bar(4, x, m + s, x, b - s); bar(5, x, y + s, x, m - s);
            bar(6, x + s, m, x + w - s, m);
            x += w + gap;
        }
    }

    std::string format(const char *f, double v) {
        char text[32];
        std::snprintf(text, sizeof(text), f, v);
        return text;
    }

    void centered(ImDrawList *draw, ImVec2 at, ImU32 c, const char *text, float size = 0) {
        ImFont *font = ImGui::GetFont();
        if (size <= 0) size = ImGui::GetFontSize();
        const ImVec2 s = font->CalcTextSizeA(size, FLT_MAX, 0, text);
        draw->AddText(font, size, { at.x - s.x / 2, at.y - s.y / 2 }, c, text);
    }

    double niceStep(double range, int count) {
        const double raw = std::fmax(range, 1E-6) / count, power = std::pow(10, std::floor(std::log10(raw)));
        const double x = raw / power;
        return power * ((x <= 1) ? 1 : (x <= 2) ? 2 : (x <= 2.5) ? 2.5 : (x <= 5) ? 5 : 10);
    }
}

struct TunerWindow::State {
    HWND window = nullptr;
    ID3D11Device *device = nullptr;
    ID3D11DeviceContext *context = nullptr;
    IDXGISwapChain *chain = nullptr;
    ID3D11RenderTargetView *target = nullptr;
    ImFont *bold = nullptr;
    UINT width = 0, height = 0;
    bool open = false, resized = false;
    double sinceFrame = 1;

    PistonEngineSimulator *simulator = nullptr;
    std::string engineName;
    DynoSession *session = nullptr;
    Driver driver;
    bool launch = false;
    int page = 0, sub = -1;      // sub: field with the table that is open
    int openGroup = 0, openedFor = -1;
    enum Tab { TabHome, TabMap, TabView, TabTools, TabDyno, TabLog };
    int tab = TabHome;
    bool showHelp = true, showTree = true, showGraph = true, showLive = true;
    int pressureUnit = 0, fuelUnit = 0;
    bool afr = false;
    bool startHeld = false, burnout = false, numberHeld = false;
    std::string file, importFile;
    Ecu::Settings imported;
    std::vector<char> importPicks;
    bool wantImport = false, wantAxes = false;
    enum Command { NoCommand, Interpolate, Smooth, Plus, Minus, Follow, EditAxes } command = NoCommand;
    const EcuTable *shownTable = nullptr;
    EcuTable correction;
    std::vector<double> copied;
    int copiedAcross = 1, editOperation = 0;
    ImGuiStyle dark, light;
    std::string message;
    double messageTime = 0;

    // Selection of the table that is shown: row is down, column across
    int row0 = 0, column0 = 0, row1 = 0, column1 = 0;
    bool editing = false, focusEdit = false;
    char edit[24] = "";
    struct Undo { Ecu::Settings settings; };
    std::vector<Undo> undo;
    float yaw = 0.72f, pitch = 0.62f;
    std::vector<double> axisEdit;

    // Dynamometer
    bool overRoad = false, atWheels = false;

    // Logger
    struct Log { float time, speed, throttle, map, lambda, target, advance, knock, pulse, duty; };
    std::deque<Log> log;
    double time = 0;
    bool logging = true;
    unsigned shownChannels = 0x3FF;
    double logSpan = 60;
    bool followLog = true;

    Ecu &ecu() { return *simulator->getEcu(); }

    static LRESULT CALLBACK procedure(HWND window, UINT message, WPARAM w, LPARAM l) {
        State *s = reinterpret_cast<State *>(GetWindowLongPtrW(window, GWLP_USERDATA));
        if (s != nullptr && ImGui::GetCurrentContext() != nullptr
            && ImGui_ImplWin32_WndProcHandler(window, message, w, l)) return 1;
        switch (message) {
            case WM_SIZE:
                if (s != nullptr && w != SIZE_MINIMIZED) {
                    s->width = LOWORD(l);
                    s->height = HIWORD(l);
                    s->resized = true;
                }
                return 0;
            case WM_CLOSE:
                if (s != nullptr) s->open = false;
                ShowWindow(window, SW_HIDE);
                return 0;
            case WM_SYSCOMMAND:
                if ((w & 0xFFF0) == SC_KEYMENU) return 0;
                break;
            default:
                break;
        }
        return DefWindowProcW(window, message, w, l);
    }

    void createTarget() {
        ID3D11Texture2D *buffer = nullptr;
        if (SUCCEEDED(chain->GetBuffer(0, IID_PPV_ARGS(&buffer)))) {
            device->CreateRenderTargetView(buffer, nullptr, &target);
            buffer->Release();
        }
    }

    void dropTarget() {
        if (target != nullptr) target->Release();
        target = nullptr;
    }

    void say(const std::string &text) { message = text; messageTime = 6; }

    void remember() {
        undo.push_back({ ecu().settings });
        if (undo.size() > 40) undo.erase(undo.begin());
    }

    // ---- Units

    double pressureScale() const { return (pressureUnit == 1) ? 14.5038 : (pressureUnit == 2) ? 100.0 : 1.0; }
    const char *pressureName() const { return (pressureUnit == 1) ? "psi" : (pressureUnit == 2) ? "kPa" : "bar"; }
    const char *pressureFormat() const { return (pressureUnit == 0) ? "%.2f" : "%.1f"; }
    double lambdaScale() const { return afr ? 14.7 : 1.0; }

    struct Shown { double scale; const char *unit, *format; double step; };     // of a field, step in its own unit
    Shown shown(const Field &f) {
        if (f.kind == Kind::Pressure) return { pressureScale(), pressureName(), pressureFormat(), f.step };
        if (f.kind == Kind::Lambda) return { lambdaScale(), afr ? "AFR" : "lambda", afr ? "%.1f" : "%.2f", afr ? 0.1 / 14.7 : f.step };
        return { f.scale, f.unit, f.format, f.step / f.scale };
    }
    // The injection can be shown as share of the cycle or as flow, both depend on the speed
    double pulseScale(double speed) {
        if (fuelUnit == 0) return 1;
        const double duty = speed / 1200;       // % for 1 ms
        return (fuelUnit == 1) ? duty
            : duty / 100 * ecu().settings.injectorFlow * simulator->getEngine()->getCylinderCount() * 0.74 * 60 / 453.6;
    }
    static constexpr double Atmosphere = 1.01325;

    // ---- Pieces

    static ImU32 cellColor(double x) {      // low is red, high is blue
        static const double stops[5][3] = { { 255, 32, 20 }, { 255, 226, 0 }, { 32, 232, 32 }, { 0, 226, 226 }, { 40, 96, 255 } };
        const double s = clamp(x) * 4;
        const int i = std::min(static_cast<int>(s), 3);
        const double f = s - i;
        const auto mix = [&](int k) { return static_cast<int>(stops[i][k] * (1 - f) + stops[i + 1][k] * f); };
        return rgb(mix(0), mix(1), mix(2));
    }

    float titleBar(const char *text, ImU32 back, ImU32 ink, const char *unit = "") {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x;
        ImDrawList *draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(p, { p.x + w, p.y + 24 }, back);
        draw->AddText(bold, 16, { p.x + 8, p.y + 3 }, ink, text);
        if (*unit) {
            const float x = p.x + 22 + bold->CalcTextSizeA(16, FLT_MAX, 0, text).x;
            draw->AddText(bold, 16, { x, p.y + 3 }, rgb(24, 52, 64), (std::string("(") + unit + ")").c_str());
        }
        ImGui::Dummy({ w, 24 });
        return w;
    }

    // Caption and frame around one setting. Several stand side by side.
    void openBox(const char *caption, float width) {
        ImGui::PushStyleColor(ImGuiCol_ChildBg, Box);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, { 6, 4 });
        ImGui::BeginChild(caption, { width, 0 }, ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        ImGui::PushFont(bold, 14);
        ImGui::TextUnformatted(caption);
        ImGui::PopFont();
    }
    void closeBox() {
        ImGui::EndChild();
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();
    }

    template <class T> static const Ecu::Item<T> *item(const std::vector<Ecu::Item<T>> &list, T Settings::*value) {
        for (const auto &i : list) if (i.value == value) return &i;
        return nullptr;
    }

    void drawField(const Field &f, float width) {
        Settings &s = ecu().settings;
        openBox(f.label, width);
        if (f.flag != nullptr) {
            bool value = s.*f.flag;
            if (ImGui::Checkbox("Habilitado", &value)) { remember(); s.*f.flag = value; }
        }
        else if (f.choice != nullptr) {
            for (size_t i = 0; i < f.choices.size(); ++i) {
                if (ImGui::RadioButton(f.choices[i], s.*f.choice == static_cast<int>(i)) && s.*f.choice != static_cast<int>(i)) {
                    remember();
                    s.*f.choice = static_cast<int>(i);
                }
            }
        }
        else if (f.number != nullptr) {
            const Shown d = shown(f);
            const auto *limits = item(Ecu::numbers(), f.number);
            double value = d.scale * (s.*f.number);
            const float unit = ImGui::CalcTextSize(d.unit).x;
            ImGui::SetNextItemWidth(std::max(width - 28 - unit, 90.0f));
            const bool entered = ImGui::InputDouble("##v", &value, d.step * d.scale, 5 * d.step * d.scale, d.format);
            const bool done = ImGui::IsItemDeactivatedAfterEdit();
            ImGui::SameLine(0, 6);
            ImGui::TextUnformatted(d.unit);
            if ((entered || done) && std::isfinite(value)) {
                const double changed = clamp(value / d.scale, limits->low, limits->high);
                if (changed != s.*f.number) {
                    if (!numberHeld) remember();
                    numberHeld = true;
                    s.*f.number = changed;
                }
            }
        }
        closeBox();
    }

    void surface(const EcuTable &table, ImVec2 size, const std::vector<double> &scales, const char *title, ImU32 back, ImU32 ink) {
        titleBar(title, back, ink);
        size.y -= 24 + ImGui::GetStyle().ItemSpacing.y;
        if (size.x < 40 || size.y < 40) return;
        ImDrawList *draw = ImGui::GetWindowDrawList();
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("surface", size);
        if (ImGui::IsItemActive()) {
            yaw += ImGui::GetIO().MouseDelta.x * 0.01f;
            pitch = clampf(pitch + ImGui::GetIO().MouseDelta.y * 0.01f, 0.1f, 1.4f);
        }
        draw->AddRectFilled(origin, { origin.x + size.x, origin.y + size.y }, rgb(0, 0, 0));

        // To the right the pressure, into the depth the speed
        const int across = table.rowCount(), deep = table.columnCount();
        if (across < 2 || deep < 2) return;
        double low = 1E12, high = -1E12;
        for (int i = 0; i < across; ++i) {
            for (int j = 0; j < deep; ++j) {
                low = std::fmin(low, table.at(i, j) * scales[j]);
                high = std::fmax(high, table.at(i, j) * scales[j]);
            }
        }
        high = std::fmax(high, low + 1E-6);
        const float scale = 0.6f * std::min(size.x, size.y);
        const float c = std::cos(yaw), s = std::sin(yaw);
        const auto project = [&](double x, double y, double z) {
            const double u = x - 0.5, v = y - 0.5, h = 0.75 * (z - 0.5);
            const double a = u * c - v * s, b = u * s + v * c;
            return ImVec2(origin.x + size.x / 2 + static_cast<float>(scale * a),
                origin.y + size.y / 2 + static_cast<float>(scale * (-b * std::sin(pitch) - h * std::cos(pitch))));
        };
        const auto height = [&](int i, int j) { return (table.at(i, j) * scales[j] - low) / (high - low); };

        // The three far edges of the box and its floor
        const int farX = (s > 0) ? 1 : 0, farY = (c > 0) ? 1 : 0;
        const ImU32 wire = rgb(255, 255, 255);
        draw->AddQuad(project(0, 0, 0), project(1, 0, 0), project(1, 1, 0), project(0, 1, 0), wire, 1);
        for (const auto &p : { std::pair<int, int>(farX, farY), { 1 - farX, farY }, { farX, 1 - farY } }) {
            draw->AddLine(project(p.first, p.second, 0), project(p.first, p.second, 1), wire);
        }
        draw->AddLine(project(farX, farY, 1), project(1 - farX, farY, 1), wire);
        draw->AddLine(project(farX, farY, 1), project(farX, 1 - farY, 1), wire);

        for (int jj = 0; jj + 1 < deep; ++jj) {
            for (int ii = 0; ii + 1 < across; ++ii) {
                const int j = (c > 0) ? deep - 2 - jj : jj, i = (s > 0) ? across - 2 - ii : ii;
                const auto corner = [&](int di, int dj) {
                    return project((i + di) / (across - 1.0), (j + dj) / (deep - 1.0), height(i + di, j + dj));
                };
                const ImVec2 a = corner(0, 0), b = corner(1, 0), d = corner(1, 1), e = corner(0, 1);
                draw->AddQuadFilled(a, b, d, e, cellColor((height(i, j) + height(i + 1, j) + height(i, j + 1) + height(i + 1, j + 1)) / 4));
                draw->AddQuad(a, b, d, e, rgb(0, 0, 0), 1);
            }
        }

        for (int k = 0; k <= 4; ++k) {
            const double t = k / 4.0;
            const int i = static_cast<int>(std::lround(t * (across - 1))), j = static_cast<int>(std::lround(t * (deep - 1)));
            const ImVec2 p = project(i / (across - 1.0), (1 - farY) - (farY ? 0.09 : -0.09), 0);
            const ImVec2 q = project((1 - farX) - (farX ? 0.09 : -0.09), j / (deep - 1.0), 0);
            centered(draw, p, wire, format(pressureFormat(), (table.rows[i] - Atmosphere) * pressureScale()).c_str(), 12);
            centered(draw, q, wire, format("%.0f", table.columns[j]).c_str(), 12);
        }

        const Ecu::Channels &live = ecu().channels();
        if (live.speed > 100) {
            const EcuTable::Weights w = table.locate(live.speed, live.map);
            const double z = table.sample(live.speed, live.map) * (scales[w.column] * (1 - w.x) + scales[std::min(w.column + 1, deep - 1)] * w.x);
            const ImVec2 p = project((w.row + w.y) / (across - 1), (w.column + w.x) / (deep - 1), (z - low) / (high - low));
            draw->AddCircleFilled(p, 6, Live);
            draw->AddCircle(p, 7, rgb(0, 0, 0), 0, 2);
        }
    }

    void openAxes(const EcuTable &table) {
        axisEdit = table.columns;
        axisEdit.insert(axisEdit.end(), table.rows.begin(), table.rows.end());
        wantAxes = true;
    }

    void axesPopup(EcuTable &table, Axis axis) {
        if (wantAxes) ImGui::OpenPopup("Editar eixos");
        wantAxes = false;
        if (!ImGui::BeginPopupModal("Editar eixos", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
        if (axisEdit.size() != table.columns.size() + table.rows.size()) {
            ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
            return;
        }
        const auto list = [&](const char *title, size_t first, size_t count, const char *f, double scale, double offset) {
            ImGui::BeginGroup();
            ImGui::TextUnformatted(title);
            for (size_t i = 0; i < count; ++i) {
                ImGui::PushID(static_cast<int>(first + i));
                ImGui::SetNextItemWidth(100);
                double value = (axisEdit[first + i] - offset) * scale;
                if (ImGui::InputDouble("##a", &value, 0, 0, f)) axisEdit[first + i] = value / scale + offset;
                ImGui::PopID();
            }
            ImGui::EndGroup();
        };
        list(Axes[static_cast<int>(axis)].name, 0, table.columns.size(), Axes[static_cast<int>(axis)].format, 1, 0);
        if (table.rowCount() > 1) {
            ImGui::SameLine(0, 24);
            list((std::string("MAP (") + pressureName() + ")").c_str(), table.columns.size(), table.rows.size(),
                pressureFormat(), pressureScale(), Atmosphere);
        }
        const int columns = static_cast<int>(table.columns.size());
        EcuTable moved;
        moved.initialize({ axisEdit.begin(), axisEdit.begin() + columns }, { axisEdit.begin() + columns, axisEdit.end() });
        const bool valid = moved.isValid();
        if (!valid) ImGui::TextColored(color(rgb(200, 0, 0)), "Os valores precisam ser crescentes");
        ImGui::BeginDisabled(!valid);
        if (ImGui::Button("Ok", { 90, 0 })) {
            remember();
            // The surface stays where it is, the points move on it
            for (int i = 0; i < moved.rowCount(); ++i) {
                for (int j = 0; j < moved.columnCount(); ++j) moved.at(i, j) = table.sample(moved.columns[j], moved.rows[i]);
            }
            table = moved;
            if (&table == &ecu().settings.fuel) ecu().forgetLearnt();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Cancelar", { 90, 0 })) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    // One-row tables lie flat, the others have the speed downwards and the pressure across
    void editTable(EcuTable &table, const Field &f, bool readOnly = false, const std::vector<int> *counts = nullptr) {
        const bool flat = table.rowCount() == 1;
        const int across = flat ? table.columnCount() : table.rowCount(), down = flat ? 1 : table.columnCount();
        const auto cell = [&](int d, int a) -> double & { return flat ? table.at(0, a) : table.at(a, d); };
        const auto speedAt = [&](int d, int a) { return table.columns[flat ? a : d]; };
        const Shown units = shown(f);
        const bool pulses = f.kind == Kind::Pulse;
        const auto scaleAt = [&](int d, int a) { return pulses ? pulseScale(speedAt(d, a)) : units.scale; };
        const char *fmt = (pulses && fuelUnit > 0) ? "%.1f" : units.format;
        const char *unit = !pulses ? units.unit : (fuelUnit == 0) ? "ms" : (fuelUnit == 1) ? "%DC" : "lb/h";
        const auto *limits = item(Ecu::tables(), f.table);

        if (shownTable != &table) {
            shownTable = &table;
            row0 = row1 = column0 = column1 = 0;
            editing = false;
        }
        // row is down, column is across
        row0 = clampIndex(row0, down); row1 = clampIndex(row1, down);
        column0 = clampIndex(column0, across); column1 = clampIndex(column1, across);
        const auto selected = [&](auto &&apply) {
            for (int d = std::min(row0, row1); d <= std::max(row0, row1); ++d) {
                for (int a = std::min(column0, column1); a <= std::max(column0, column1); ++a) apply(d, a);
            }
        };
        const auto change = [&](auto &&operation) {
            if (readOnly) return;
            remember();
            selected([&](int d, int a) {
                const double k = scaleAt(d, a);
                cell(d, a) = clamp(operation(cell(d, a) * k) / k, limits ? limits->low : -1E9, limits ? limits->high : 1E9);
            });
        };
        const auto shift = [&](double steps) {      // in the unit of the table itself
            if (readOnly) return;
            remember();
            selected([&](int d, int a) { cell(d, a) = clamp(cell(d, a) + steps * units.step, limits->low, limits->high); });
        };
        const auto interpolate = [&](bool horizontal, bool vertical) {
            if (readOnly) return;
            remember();
            const int r0 = std::min(row0, row1), r1 = std::max(row0, row1), c0 = std::min(column0, column1), c1 = std::max(column0, column1);
            const EcuTable old = table;
            const auto was = [&](int d, int a) { return flat ? old.at(0, a) : old.at(a, d); };
            const std::vector<double> &h = flat ? table.columns : table.rows, &v = flat ? table.rows : table.columns;
            for (int d = r0; d <= r1; ++d) {
                for (int a = c0; a <= c1; ++a) {
                    const double x = (c1 > c0) ? (h[a] - h[c0]) / (h[c1] - h[c0]) : 0, y = (r1 > r0) ? (v[d] - v[r0]) / (v[r1] - v[r0]) : 0;
                    if (horizontal && vertical) {
                        cell(d, a) = (was(r0, c0) * (1 - x) + was(r0, c1) * x) * (1 - y) + (was(r1, c0) * (1 - x) + was(r1, c1) * x) * y;
                    }
                    else if (horizontal) cell(d, a) = was(d, c0) * (1 - x) + was(d, c1) * x;
                    else cell(d, a) = was(r0, a) * (1 - y) + was(r1, a) * y;
                }
            }
        };
        const auto smooth = [&] {
            if (readOnly) return;
            remember();
            const EcuTable old = table;
            selected([&](int d, int a) {
                double sum = 0, weights = 0;
                for (int k = -1; k <= 1; ++k) {
                    for (int l = -1; l <= 1; ++l) {
                        if (d + k < 0 || d + k >= down || a + l < 0 || a + l >= across) continue;
                        const double weight = (k == 0 && l == 0) ? 4 : (k == 0 || l == 0) ? 1 : 0.5;
                        sum += weight * (flat ? old.at(0, a + l) : old.at(a + l, d + k));
                        weights += weight;
                    }
                }
                cell(d, a) = sum / weights;
            });
        };

        // ---- Grid
        const ImVec2 space = ImGui::GetContentRegionAvail();
        const float head = 40, side = flat ? 60.0f : 54.0f;
        const float cw = clampf((space.x - side - 6) / across, 34.0f, flat ? 110.0f : 90.0f);
        const float ch = flat ? 30.0f : clampf((space.y - head - 6) / down, 18.0f, 30.0f);
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        ImDrawList *draw = ImGui::GetWindowDrawList();
        const float sheet = flat ? head + ch + 60 : std::max(space.y - 4, head + ch * down);
        draw->AddRectFilled({ origin.x, origin.y + 19 }, { origin.x + space.x - 2, origin.y + sheet }, rgb(255, 255, 255));
        draw->AddRect({ origin.x - 1, origin.y + 18 }, { origin.x + space.x - 1, origin.y + sheet }, rgb(60, 60, 60));
        ImGui::PushID(&table);
        ImGui::InvisibleButton("grid", { side + cw * across, head + ch * down });
        const bool hovered = ImGui::IsItemHovered(), held = ImGui::IsItemActive();
        ImGui::PopID();
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const int overA = clampIndex(static_cast<int>((mouse.x - origin.x - side) / cw), across);
        const int overD = down - 1 - clampIndex(static_cast<int>((mouse.y - origin.y - head) / ch), down);
        if (hovered && ImGui::IsMouseClicked(0)) {
            editing = false;
            if (!ImGui::GetIO().KeyShift) { row0 = overD; column0 = overA; }
            row1 = overD; column1 = overA;
        }
        else if (held) { row1 = overD; column1 = overA; }
        const auto beginEdit = [&](const char *text, int operation) {
            if (readOnly) return;
            editing = focusEdit = true;
            editOperation = operation;
            std::snprintf(edit, sizeof(edit), "%s", text);
        };
        if (hovered && ImGui::IsMouseDoubleClicked(0)) beginEdit(format(fmt, cell(row0, column0) * scaleAt(row0, column0)).c_str(), 0);

        double low = 1E12, high = -1E12;
        for (int d = 0; d < down; ++d) {
            for (int a = 0; a < across; ++a) {
                low = std::fmin(low, cell(d, a) * scaleAt(d, a));
                high = std::fmax(high, cell(d, a) * scaleAt(d, a));
            }
        }
        const bool level = high - low < 1E-9;

        const Ecu::Channels &live = ecu().channels();
        const AxisInfo &axis = Axes[static_cast<int>(f.axis)];
        const double liveValue = axis.live(live);
        const EcuTable::Weights w = table.locate(flat ? liveValue : live.speed, live.map);
        const bool alive = flat ? liveValue >= table.columns.front() - 1 && (f.axis != Axis::Speed || live.speed > 100) : live.speed > 100;
        const float liveA = static_cast<float>(flat ? w.column + w.x : w.row + w.y), liveD = static_cast<float>(flat ? 0 : w.column + w.x);
        const int nearA = static_cast<int>(liveA + 0.5f), nearD = static_cast<int>(liveD + 0.5f);
        const auto corner = [&](int d, int a) { return ImVec2(origin.x + side + a * cw, origin.y + head + (down - 1 - d) * ch); };
        const int r0 = std::min(row0, row1), r1 = std::max(row0, row1), c0 = std::min(column0, column1), c1 = std::max(column0, column1);

        const ImU32 black = rgb(16, 16, 16);
        const std::string across_ = flat ? axis.name : std::string("MAP  ( ") + pressureName() + " )";
        draw->AddText(bold, 14, { origin.x + side + 6, origin.y }, black, across_.c_str());
        const float size = clampf(cw / 3.1f, 12.0f, 17.0f);
        const auto header = [&](ImVec2 a, ImVec2 b, bool picked, bool here, const std::string &text) {
            draw->AddRectFilled(a, b, here ? Live : picked ? rgb(166, 166, 166) : rgb(250, 250, 250));
            draw->AddRect(a, b, rgb(205, 205, 205));
            centered(draw, { (a.x + b.x) / 2, (a.y + b.y) / 2 }, black, text.c_str(), 13);
        };
        header({ origin.x, origin.y + 20 }, { origin.x + side, origin.y + head }, false, false, flat ? "" : unit);
        for (int a = 0; a < across; ++a) {
            const float x = origin.x + side + a * cw;
            header({ x, origin.y + 20 }, { x + cw, origin.y + head }, a >= c0 && a <= c1, alive && a == nearA, flat
                ? format(axis.format, table.columns[a]) : format(pressureFormat(), (table.rows[a] - Atmosphere) * pressureScale()));
        }
        for (int d = 0; d < down; ++d) {
            const float y = corner(d, 0).y;
            header({ origin.x, y }, { origin.x + side, y + ch }, !flat && d >= r0 && d <= r1, !flat && alive && d == nearD,
                flat ? unit : format("%.0f", table.columns[d]));
            for (int a = 0; a < across; ++a) {
                const ImVec2 p = corner(d, a), q = { p.x + cw, p.y + ch };
                const bool picked = d >= r0 && d <= r1 && a >= c0 && a <= c1;
                const double value = cell(d, a) * scaleAt(d, a);
                const bool empty = counts != nullptr && (*counts)[a * down + d] == 0;
                const ImU32 back = picked ? rgb(190, 0, 0) : empty ? rgb(255, 255, 255)
                    : level ? cellColor(0) : cellColor((value - low) / (high - low));
                draw->AddRectFilled(p, q, back);
                draw->AddRect(p, q, rgb(255, 255, 255, 190));
                if (!empty) draw->AddText(ImGui::GetFont(), size, { p.x + 3, (p.y + q.y - size) / 2 - 1 }, picked ? rgb(255, 255, 255) : black, format(fmt, value).c_str());
                if (&table == &ecu().settings.fuel && ecu().isLearnt(a, d)) {
                    draw->AddTriangleFilled({ q.x - 7, p.y + 1 }, { q.x - 1, p.y + 1 }, { q.x - 1, p.y + 7 }, black);
                }
            }
        }
        if (alive) {
            const ImVec2 p = { origin.x + side + (liveA + 0.5f) * cw, origin.y + head + (down - 1 - liveD + 0.5f) * ch };
            draw->AddCircle(p, 10, rgb(0, 0, 0), 0, 5);
            draw->AddCircle(p, 10, Live, 0, 3);
        }

        // ---- Keyboard, the same keys as in the program it is modelled on
        const ImGuiIO &io = ImGui::GetIO();
        if (editing) {
            const ImVec2 a = corner(row0, column0), after = ImGui::GetCursorScreenPos();
            ImGui::SetCursorScreenPos({ a.x - 2, a.y - 2 });
            ImGui::SetNextItemWidth(std::max(cw + 4, 72.0f));
            if (focusEdit) ImGui::SetKeyboardFocusHere();
            const char *hint = (editOperation == 1) ? "somar" : (editOperation == 2) ? "x" : "";
            const bool enter = ImGui::InputTextWithHint("##edit", hint, edit, sizeof(edit),
                ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_CharsDecimal);
            if (enter) {
                for (char *c = edit; *c; ++c) if (*c == ',') *c = '.';
                char *end = nullptr;
                const double value = std::strtod(edit, &end);
                if (end != edit && std::isfinite(value)) {
                    change([&](double v) { return (editOperation == 1) ? v + value : (editOperation == 2) ? v * value : value; });
                }
                editing = false;
            }
            else if (!focusEdit && !ImGui::IsItemActive()) editing = false;
            focusEdit = false;
            ImGui::SetCursorScreenPos(after);
            ImGui::Dummy({ 0, 0 });
        }
        else if (ImGui::IsWindowFocused(ImGuiFocusedFlags_ChildWindows) && !io.WantTextInput && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)) {
            const auto go = [&](int d, int a) {
                row1 = clampIndex(d, down);
                column1 = clampIndex(a, across);
                if (!io.KeyShift) { row0 = row1; column0 = column1; }
            };
            const auto key = [](ImGuiKey k) { return ImGui::IsKeyPressed(k); };
            if (key(ImGuiKey_LeftArrow)) go(row1, column1 - 1);
            if (key(ImGuiKey_RightArrow)) go(row1, column1 + 1);
            if (key(ImGuiKey_UpArrow)) go(row1 + 1, column1);
            if (key(ImGuiKey_DownArrow)) go(row1 - 1, column1);
            if (key(ImGuiKey_Home)) go(row1, 0);
            if (key(ImGuiKey_End)) go(row1, across - 1);
            if (key(ImGuiKey_PageUp)) go(down - 1, column1);
            if (key(ImGuiKey_PageDown)) go(0, column1);
            const double steps = io.KeyCtrl ? 10 : io.KeyShift ? 0.1 : 1;
            if (key(ImGuiKey_KeypadAdd) || key(ImGuiKey_Equal)) shift(steps);
            if (key(ImGuiKey_KeypadSubtract) || key(ImGuiKey_Minus)) shift(-steps);
            if (io.KeyCtrl) {
                if (key(ImGuiKey_C)) {
                    copied.clear();
                    selected([&](int d, int a) { copied.push_back(cell(d, a)); });
                    copiedAcross = c1 - c0 + 1;
                }
                if (key(ImGuiKey_V) && !copied.empty() && !readOnly) {
                    remember();
                    for (size_t i = 0; i < copied.size(); ++i) {
                        const int d = r0 + static_cast<int>(i) / copiedAcross, a = c0 + static_cast<int>(i) % copiedAcross;
                        if (d < down && a < across) cell(d, a) = clamp(copied[i], limits->low, limits->high);
                    }
                }
            }
            else {
                if (key(ImGuiKey_I)) interpolate(true, true);
                if (key(ImGuiKey_H)) interpolate(true, false);
                if (key(ImGuiKey_V)) interpolate(false, true);
                if (key(ImGuiKey_G)) smooth();
                if (key(ImGuiKey_S) && alive) { row0 = row1 = nearD; column0 = column1 = nearA; }
                if (key(ImGuiKey_A)) beginEdit("", 1);
                else if (key(ImGuiKey_M)) beginEdit("", 2);
                else if (key(ImGuiKey_Space)) beginEdit("", 0);
                else {
                    for (int k = 0; k < io.InputQueueCharacters.Size; ++k) {
                        const unsigned c = io.InputQueueCharacters[k];
                        if (c < '0' || c > '9') continue;
                        const char text[2] = { static_cast<char>(c), 0 };
                        beginEdit(text, 0);
                    }
                }
            }
        }
        // From the ribbon
        if (command == Interpolate) interpolate(true, true);
        if (command == Smooth) smooth();
        if (command == Plus || command == Minus) shift(command == Plus ? 1 : -1);
        if (command == Follow && alive) { row0 = row1 = nearD; column0 = column1 = nearA; }
        if (command == EditAxes && !readOnly) openAxes(table);
        command = NoCommand;
        axesPopup(table, f.axis);
    }

    static int clampIndex(int i, int count) { return std::max(0, std::min(i, count - 1)); }
    static float clampf(float v, float a, float b) { return std::max(a, std::min(v, b)); }

    void curve(const EcuTable &table, const Field &f, float height) {
        const Shown units = shown(f);
        const AxisInfo &axis = Axes[static_cast<int>(f.axis)];
        ImPlot::PushStyleColor(ImPlotCol_PlotBg, color(rgb(0, 0, 0)));
        ImPlot::PushStyleColor(ImPlotCol_FrameBg, color(rgb(0, 0, 0)));
        ImPlot::PushStyleColor(ImPlotCol_AxisText, color(rgb(255, 255, 255)));
        if (ImPlot::BeginPlot("##curve", { -1, height }, ImPlotFlags_NoLegend | ImPlotFlags_NoMenus)) {
            std::vector<double> y;
            for (size_t j = 0; j < table.values.size(); ++j) {
                y.push_back(table.values[j] * ((f.kind == Kind::Pulse) ? pulseScale(table.columns[j]) : units.scale));
            }
            const auto range = std::minmax_element(y.begin(), y.end());
            const double margin = std::fmax(0.15 * (*range.second - *range.first), 5 * units.step * units.scale);
            ImPlot::SetupAxes(axis.name, units.unit);
            ImPlot::SetupAxesLimits(table.columns.front(), table.columns.back(), *range.first - margin, *range.second + margin, ImPlotCond_Always);
            // The part of the curve in use is yellow
            const double live = axis.live(ecu().channels());
            if (live >= table.columns.front() && table.columnCount() > 1) {
                const EcuTable::Weights w = table.locate(live);
                const double x[2] = { table.columns[w.column], table.columns[std::min(w.column + 1, table.columnCount() - 1)] };
                const double top[2] = { *range.second + margin, *range.second + margin };
                ImPlotSpec spec;
                spec.FillColor = color(rgb(255, 240, 0, 200));
                ImPlot::PlotShaded("##n", x, top, 2, *range.first - margin, spec);
            }
            ImPlotSpec spec;
            spec.LineColor = color(rgb(40, 190, 255));
            spec.LineWeight = 2.5f;
            spec.Marker = ImPlotMarker_Circle;
            spec.MarkerSize = 3;
            ImPlot::PlotLine("##l", table.columns.data(), y.data(), table.columnCount(), spec);
            ImPlot::EndPlot();
        }
        ImPlot::PopStyleColor(3);
    }

    // ---- Files

    std::string pickFile(bool save, const char *extension, const char *filter) {
        char name[MAX_PATH] = "";
        std::string proposed = engineName;
        for (char &c : proposed) if (std::string("\\/:*?\"<>|").find(c) != std::string::npos) c = '_';
        std::snprintf(name, sizeof(name), "%s.%s", proposed.c_str(), extension);
        if (!save) name[0] = 0;
        OPENFILENAMEA dialog = {};
        dialog.lStructSize = sizeof(dialog);
        dialog.hwndOwner = window;
        dialog.lpstrFilter = filter;
        dialog.lpstrFile = name;
        dialog.nMaxFile = MAX_PATH;
        dialog.lpstrDefExt = extension;
        dialog.Flags = OFN_NOCHANGEDIR | (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
        const BOOL picked = save ? GetSaveFileNameA(&dialog) : GetOpenFileNameA(&dialog);
        return picked ? name : "";
    }

    static constexpr const char *TuneFilter = "Mapas (*.tune)\0*.tune\0";

    void newMap() {
        remember();
        const bool on = ecu().settings.active;
        ecu().settings = ecu().createBase();
        ecu().settings.active = on;
        ecu().forgetLearnt();
        file.clear();
        say("Mapa base criado a partir do motor");
    }

    void openMap() {
        const std::string name = pickFile(false, "tune", TuneFilter);
        if (name.empty()) return;
        remember();
        const bool good = ecu().load(name);
        if (good) file = name;
        else undo.pop_back();
        say(good ? "Mapa aberto" : "Arquivo inválido, nada foi mudado");
    }

    void saveMap(bool as) {
        const std::string name = (as || file.empty()) ? pickFile(true, "tune", TuneFilter) : file;
        if (name.empty()) return;
        const bool good = ecu().save(name);
        if (good) file = name;
        say(good ? "Mapa salvo" : "Não foi possível salvar");
    }

    void undoLast() {
        if (undo.empty()) return;
        ecu().settings = undo.back().settings;
        undo.pop_back();
    }

    void beginImport() {
        importFile = pickFile(false, "tune", TuneFilter);
        if (importFile.empty()) return;
        Ecu other;
        other.settings = ecu().settings;
        if (!other.load(importFile)) { say("Arquivo inválido"); return; }
        imported = other.settings;
        importPicks.assign(pages().size(), 0);
        wantImport = true;
    }

    void importPopup() {
        if (wantImport) ImGui::OpenPopup("Importar funções");
        wantImport = false;
        if (!ImGui::BeginPopupModal("Importar funções", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
        ImGui::TextUnformatted(importFile.c_str());
        ImGui::Separator();
        for (int g = 0; g < IM_ARRAYSIZE(Groups); ++g) {
            std::vector<size_t> members;
            for (size_t i = 0; i < pages().size(); ++i) if (pages()[i].group == g && !pages()[i].fields.empty()) members.push_back(i);
            if (members.empty()) continue;
            if (g % 3 != 0) ImGui::SameLine(0, 18);
            ImGui::BeginGroup();
            bool all = std::all_of(members.begin(), members.end(), [&](size_t i) { return importPicks[i] != 0; });
            ImGui::PushFont(bold);
            if (ImGui::Checkbox(Groups[g].name, &all)) for (size_t i : members) importPicks[i] = all;
            ImGui::PopFont();
            ImGui::Indent();
            for (size_t i : members) {
                bool picked = importPicks[i] != 0;
                ImGui::PushID(static_cast<int>(i));
                if (ImGui::Checkbox(pages()[i].name, &picked)) importPicks[i] = picked;
                ImGui::PopID();
            }
            ImGui::Unindent();
            ImGui::EndGroup();
        }
        ImGui::Separator();
        if (ImGui::Button("Ok", { 100, 0 })) {
            remember();
            Settings &s = ecu().settings;
            const std::vector<double> columns = s.fuel.columns, rows = s.fuel.rows;
            for (size_t i = 0; i < pages().size(); ++i) {
                if (!importPicks[i]) continue;
                for (const Field &f : pages()[i].fields) {
                    if (f.number) s.*f.number = imported.*f.number;
                    if (f.flag) s.*f.flag = imported.*f.flag;
                    if (f.table) s.*f.table = imported.*f.table;
                    if (f.choice) s.*f.choice = imported.*f.choice;
                }
            }
            if (columns != s.fuel.columns || rows != s.fuel.rows) ecu().forgetLearnt();
            say("Funções importadas");
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancelar", { 100, 0 })) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    // ---- Ribbon

    // Small drawings of our own
    void icon(ImDrawList *d, ImVec2 a, ImU32 c, const char *sign) {
        const ImU32 w = rgb(255, 255, 255), k = rgb(40, 40, 40);
        const auto at = [&](float x, float y) { return ImVec2(a.x + x, a.y + y); };
        const std::string s = sign;
        if (s == "open") {
            d->AddRectFilled(at(3, 6), at(16, 12), rgb(230, 150, 20), 2);
            d->AddRectFilled(at(3, 9), at(29, 29), rgb(230, 150, 20), 2);
            const ImVec2 front[] = { at(8, 15), at(34, 15), at(29, 29), at(3, 29) };
            d->AddConvexPolyFilled(front, 4, rgb(255, 200, 80));
            return;
        }
        d->AddRectFilled(a, at(34, 34), c, 3);
        if (s == "fuel") {
            d->AddRectFilled(at(13, 5), at(21, 15), w, 2);
            d->AddTriangleFilled(at(13, 15), at(21, 15), at(17, 21), w);
            for (int i = -2; i <= 2; ++i) d->AddLine(at(17.0f + i, 22), at(17.0f + 3.4f * i, 30), w, 1.4f);
        }
        else if (s == "spark") {
            d->AddRectFilled(at(13, 4), at(21, 12), w, 2);
            d->AddRectFilled(at(10, 12), at(24, 17), w);
            d->AddRectFilled(at(14, 17), at(20, 23), w);
            d->AddPolyline(std::vector<ImVec2>{ at(16, 24), at(20, 26), at(15, 28), at(19, 31) }.data(), 4, rgb(255, 60, 0), 2);
        }
        else if (s == "tools") {
            d->AddLine(at(8, 26), at(25, 9), w, 5);
            d->AddCircle(at(25, 9), 5, w, 0, 3);
            d->AddCircleFilled(at(8, 26), 4, w);
        }
        else if (s == "tree") {
            for (int i = 0; i < 3; ++i) {
                d->AddCircleFilled(at(10, 7.0f + 7 * i), 2.5f, rgb(255, 220, 60));
                d->AddCircleFilled(at(24, 7.0f + 7 * i), 2.5f, rgb(255, 220, 60));
            }
            d->AddCircleFilled(at(10, 29), 2.5f, rgb(60, 230, 60));
            d->AddCircleFilled(at(24, 29), 2.5f, rgb(60, 230, 60));
            d->AddLine(at(17, 4), at(17, 31), w, 2);
        }
        else if (s == "engine") {
            d->AddRectFilled(at(8, 13), at(25, 26), w, 2);
            d->AddRectFilled(at(12, 7), at(21, 11), w);
            d->AddLine(at(16, 10), at(16, 14), w, 2);
            d->AddRectFilled(at(25, 16), at(30, 23), w);
            d->AddRectFilled(at(4, 16), at(8, 23), w);
        }
        else if (s == "sensor") {
            d->AddCircle(at(17, 19), 11, w, 0, 2.5f);
            d->AddLine(at(17, 19), at(24, 12), w, 2.5f);
            d->AddCircleFilled(at(17, 19), 2.5f, w);
        }
        else if (s == "bell") {
            d->AddCircleFilled(at(17, 14), 8, w);
            d->AddRectFilled(at(9, 14), at(25, 24), w);
            d->AddLine(at(6, 25), at(28, 25), w, 2.5f);
            d->AddCircleFilled(at(17, 28), 2.5f, w);
        }
        else if (s == "screen") {
            d->AddRect(at(5, 8), at(29, 25), w, 2, 2.5f);
            d->AddLine(at(12, 29), at(22, 29), w, 2.5f);
        }
        else if (s == "check") {
            d->AddLine(at(7, 18), at(14, 26), w, 4);
            d->AddLine(at(14, 26), at(28, 8), w, 4);
        }
        else if (s == "grid") {
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
                d->AddRectFilled(at(5.0f + 8.5f * i, 5.0f + 8.5f * j), at(12.0f + 8.5f * i, 12.0f + 8.5f * j), (i + j) % 3 ? w : rgb(190, 220, 250));
            }
        }
        else if (s == "log") {
            d->AddRectFilled(at(4, 5), at(30, 29), w, 1);
            d->AddPolyline(std::vector<ImVec2>{ at(6, 24), at(12, 14), at(17, 20), at(22, 9), at(28, 16) }.data(), 5, rgb(220, 30, 30), 2);
        }
        else if (s == "dyno") {
            d->AddCircle(at(11, 21), 8, w, 0, 2.5f);
            d->AddCircle(at(25, 21), 5, w, 0, 2.5f);
            d->AddLine(at(3, 30), at(31, 30), w, 2);
        }
        else if (s == "import") {
            d->AddRectFilled(at(5, 5), at(22, 29), rgb(255, 255, 255, 120));
            d->AddTriangleFilled(at(12, 19), at(20, 11), at(20, 27), rgb(40, 220, 60));
            d->AddRectFilled(at(20, 15), at(31, 23), rgb(40, 220, 60));
        }
        else if (s == "power") {
            d->AddCircle(at(17, 18), 10, w, 0, 3);
            d->AddRectFilled(at(14, 5), at(20, 13), c);
            d->AddLine(at(17, 5), at(17, 17), w, 3);
        }
        else if (s == "start") {
            d->AddCircleFilled(at(17, 17), 15, rgb(225, 225, 225));
            d->AddCircle(at(17, 17), 15, k, 0, 1.5f);
            centered(d, at(17, 17), k, "START", 10);
        }
        else {
            const ImVec2 z = bold->CalcTextSizeA(19, FLT_MAX, 0, sign);
            d->AddText(bold, 19, at(17 - z.x / 2, 17 - z.y / 2), w, sign);
        }
    }

    bool big(const char *label, ImU32 c, const char *sign, bool lit = false) {
        // A space breaks the label when it is long
        std::string text = label;
        if (ImGui::CalcTextSize(label).x > 62) {
            const size_t middle = text.rfind(' ');
            if (middle != std::string::npos) text[middle] = '\n';
        }
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const ImVec2 size = { std::max(ImGui::CalcTextSize(text.c_str()).x + 10, 52.0f), 72 };
        const bool pressed = ImGui::InvisibleButton(label, size);
        ImDrawList *draw = ImGui::GetWindowDrawList();
        if (lit || ImGui::IsItemHovered()) draw->AddRectFilled(p, { p.x + size.x, p.y + size.y }, lit ? rgb(214, 214, 214) : rgb(226, 232, 240));
        const float x = p.x + size.x / 2;
        icon(draw, { x - 17, p.y + 2 }, c, sign);
        float y = p.y + 38;
        for (size_t from = 0; from <= text.size();) {
            const size_t to = std::min(text.find('\n', from), text.size());
            const std::string line = text.substr(from, to - from);
            draw->AddText(ImGui::GetFont(), 15, { x - ImGui::GetFont()->CalcTextSizeA(15, FLT_MAX, 0, line.c_str()).x / 2, y }, rgb(30, 30, 30), line.c_str());
            y += 15;
            from = to + 1;
        }
        ImGui::SameLine(0, 2);
        return pressed;
    }

    bool minor(const char *label, ImU32 c, bool lit = false) {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const ImVec2 size = { ImGui::CalcTextSize(label).x + 30, 22 };
        const bool pressed = ImGui::InvisibleButton(label, size);
        ImDrawList *draw = ImGui::GetWindowDrawList();
        if (lit || ImGui::IsItemHovered()) draw->AddRectFilled(p, { p.x + size.x, p.y + size.y }, lit ? rgb(200, 214, 228) : rgb(222, 230, 238), 3);
        draw->AddRectFilled({ p.x + 5, p.y + 5 }, { p.x + 17, p.y + 17 }, c, 3);
        draw->AddText({ p.x + 23, p.y + 2 }, rgb(30, 30, 30), label);
        return pressed;
    }

    template <class T> void ribbonGroup(const char *name, T &&content) {
        const float top = ImGui::GetCursorPosY();
        ImGui::BeginGroup();
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, { 2, 1 });
        ImGui::BeginGroup();
        content();
        ImGui::EndGroup();
        ImGui::PopStyleVar();
        ImGui::EndGroup();
        const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
        ImDrawList *draw = ImGui::GetWindowDrawList();
        centered(draw, { (a.x + b.x) / 2, a.y + 83 }, rgb(90, 90, 90), name, 13);
        draw->AddLine({ b.x + 6, a.y }, { b.x + 6, a.y + 90 }, rgb(205, 205, 205));
        ImGui::SameLine(0, 13);
        ImGui::SetCursorPosY(top);
    }

    void column(std::initializer_list<const char *> labels, std::initializer_list<ImU32> colors, int *pressed) {
        ImGui::BeginGroup();
        int i = 0;
        *pressed = -1;
        for (const char *label : labels) {
            if (minor(label, *(colors.begin() + i))) *pressed = i;
            ++i;
        }
        ImGui::EndGroup();
        ImGui::SameLine(0, 4);
    }

    void drawRibbon() {
        constexpr ImU32 blue = rgb(30, 110, 190), red = rgb(200, 26, 32), green = rgb(48, 150, 30), grey = rgb(120, 124, 130),
            orange = rgb(238, 130, 0), purple = rgb(104, 60, 150), yellow = rgb(226, 176, 0);
        Ecu &unit = ecu();
        int hit;
        ImGui::BeginChild("ribbon", { 0, 98 }, 0, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        const ImVec2 o = ImGui::GetWindowPos(), z = ImGui::GetWindowSize();
        ImGui::GetWindowDrawList()->AddRectFilled(o, { o.x + z.x, o.y + z.y }, rgb(248, 248, 248));
        ImGui::SetCursorPos({ 6, 3 });
        if (tab == TabHome) {
            ribbonGroup("Programas", [&] {
                if (big("Datalogger", green, "log")) tab = TabLog;
                if (big("Dinamômetro", rgb(60, 90, 80), "dyno")) tab = TabDyno;
            });
            ribbonGroup("Arquivos", [&] {
                if (big("Abrir", yellow, "open")) openMap();
                column({ "Salvar", "Salvar como...", "Novo mapa base" }, { red, red, grey }, &hit);
                if (hit == 0) saveMap(false);
                if (hit == 1) saveMap(true);
                if (hit == 2) newMap();
                if (big("Importar funções", red, "import")) beginImport();
            });
            ribbonGroup("ECU", [&] {
                const bool active = unit.settings.active;
                if (big(active ? "ECU ativa" : "ECU original", active ? green : grey, "power", active)) {
                    remember();
                    unit.settings.active = !active;
                }
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("Original: o motor usa os valores do script.\nAtiva: usa estes mapas.");
            });
            drawEditGroup();
            ribbonGroup("Datalogger", [&] {
                column({ "Iniciar log", "Parar log", "Apagar memória" }, { red, grey, green }, &hit);
                if (hit == 0) logging = true;
                if (hit == 1) logging = false;
                if (hit == 2) log.clear();
            });
            ribbonGroup("Status", [&] {
                const auto state = [&](const char *text, bool good) { minor(text, good ? green : grey, false); };
                ImGui::BeginGroup();
                state(unit.settings.active ? "ECU conectada" : "ECU fora", unit.settings.active);
                state(ModeNames[static_cast<int>(unit.channels().mode)], unit.channels().speed > 100);
                state(logging ? "Gravando log" : "Log parado", logging);
                ImGui::EndGroup();
            });
            ribbonGroup("Nome do mapa", [&] {
                const size_t slash = file.find_last_of("/\\");
                std::string name = file.empty() ? engineName + " (não salvo)" : file.substr(slash == std::string::npos ? 0 : slash + 1);
                ImGui::SetNextItemWidth(190);
                ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 22);
                ImGui::InputText("##name", name.data(), name.size() + 1, ImGuiInputTextFlags_ReadOnly);
            });
            ribbonGroup("Motor", [&] {
                big("Partida", rgb(248, 248, 248), "start");
                if (ImGui::IsItemActive()) startHeld = true;
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("Segure para dar partida");
            });
        }
        else if (tab == TabMap) {
            ribbonGroup("Mapa", [&] {
                static const char *signs[] = { "fuel", "spark", "tools", "tree", "engine", "sensor", "bell", "screen" };
                static const char *names[] = { "Mapas de combustível", "Mapas de ignição", "Outras funções", "Funções de arrancada", "Config. do motor", "Sensores e calibração", "Config. de alertas", "Config. da interface" };
                if (big("Painel de diagnóstico", green, "check")) go("Painel de diagnóstico");
                for (int g = 0; g < DiagnosticGroup; ++g) {
                    if (big(names[g], Groups[g].color, signs[g], pages()[page].group == g)) ImGui::OpenPopup(names[g]);
                    ImGui::SetNextWindowPos({ ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y });
                    if (!ImGui::BeginPopup(names[g])) continue;
                    for (size_t i = 0; i < pages().size(); ++i) {
                        const Page &p = pages()[i];
                        if (p.group != g || (p.available && !p.available(unit))) continue;
                        if (ImGui::MenuItem(p.name, nullptr, page == static_cast<int>(i))) { page = static_cast<int>(i); sub = -1; }
                    }
                    ImGui::EndPopup();
                }
            });
            drawEditGroup();
        }
        else if (tab == TabView) {
            ribbonGroup("Painéis", [&] {
                if (big("Ajuda F1", blue, "?", showHelp)) showHelp = !showHelp;
                if (big("Acesso F2", orange, "=", showTree)) showTree = !showTree;
                if (big("Gráfico F3", purple, "3D", showGraph)) showGraph = !showGraph;
                if (big("Tempo real F4", green, "RT", showLive)) showLive = !showLive;
                if (big("Só o mapa F5", grey, "grid")) onlyTable();
            });
        }
        else if (tab == TabTools) {
            ribbonGroup("Mapa", [&] {
                if (big("Gerar mapa base", grey, "grid")) newMap();
                if (unit.hasInjection()) {
                    if (big("Preencher aprendido", blue, "fuel")) fillLearnt();
                    if (big("Correção da sonda", green, "O2")) go("Correção pela sonda (datalogger)");
                }
            });
            ribbonGroup("Motor", [&] {
                if (big("Motor frio", rgb(60, 140, 220), "F")) simulator->getThermal().temperature = 15;
                if (big("Motor quente", red, "Q")) simulator->getThermal().temperature = EngineThermal::Warm;
            });
            ribbonGroup("Alertas", [&] { if (big("Limpar alertas", orange, "!")) unit.clearAlerts(); });
        }
        ImGui::Dummy({ 0, 0 });
        ImGui::EndChild();
        importPopup();
    }

    void drawEditGroup() {
        constexpr ImU32 blue = rgb(30, 110, 190), red = rgb(200, 26, 32), green = rgb(48, 150, 30);
        int hit;
        ribbonGroup("Edição", [&] {
            if (big("Editar eixos", rgb(120, 124, 130), "grid")) command = EditAxes;
            column({ "Interpolar (I)", "Suavizar (G)", "Desfazer" }, { blue, blue, red }, &hit);
            if (hit == 0) command = Interpolate;
            if (hit == 1) command = Smooth;
            if (hit == 2) undoLast();
            column({ "Aumentar (+)", "Diminuir (-)", "Ir ao ponto (S)" }, { green, red, rgb(226, 196, 0) }, &hit);
            if (hit == 0) command = Plus;
            if (hit == 1) command = Minus;
            if (hit == 2) command = Follow;
        });
    }

    void go(const char *name) {
        for (size_t i = 0; i < pages().size(); ++i) if (std::string(pages()[i].name) == name) { page = static_cast<int>(i); sub = -1; }
    }

    void onlyTable() {
        const bool any = showHelp || showTree || showGraph || showLive;
        showHelp = showTree = showGraph = showLive = !any;
    }

    void fillLearnt() {
        remember();
        say("Mapa preenchido: " + format("%.0f", 100 * ecu().fillFromLearnt()) + "% das células vistas, o resto estimado");
    }

    void drawTree(float height) {
        const Ecu &unit = ecu();
        static const char *signs[] = { "fuel", "spark", "tools", "tree", "engine", "sensor", "bell", "screen", "check" };
        ImGui::PushStyleColor(ImGuiCol_ChildBg, rgb(255, 255, 255));
        ImGui::BeginChild("tree", { 262, height }, ImGuiChildFlags_Borders);
        ImGui::PopStyleColor();
        ImGui::PushFont(bold);
        ImGui::TextUnformatted("Painel de acesso rápido");
        ImGui::PopFont();
        ImGui::BeginChild("list");
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, { 0, 0 });
        ImDrawList *draw = ImGui::GetWindowDrawList();
        const float width = ImGui::GetContentRegionAvail().x;
        if (openedFor != page) { openGroup = pages()[page].group; openedFor = page; }
        for (int g = 0; g < IM_ARRAYSIZE(Groups); ++g) {
            const ImVec2 p = ImGui::GetCursorScreenPos();
            if (ImGui::InvisibleButton(Groups[g].name, { width, 25 })) {
                if (g == DiagnosticGroup) go("Painel de diagnóstico");
                else openGroup = (openGroup == g) ? -1 : g;
            }
            draw->AddRectFilled(p, { p.x + width, p.y + 24 }, Groups[g].color);
            if (ImGui::IsItemHovered()) draw->AddRectFilled(p, { p.x + width, p.y + 24 }, rgb(255, 255, 255, 50));
            // The big drawing, scaled down
            const int from = draw->VtxBuffer.Size;
            icon(draw, p, Groups[g].color, signs[g]);
            for (int v = from; v < draw->VtxBuffer.Size; ++v) {
                ImVec2 &q = draw->VtxBuffer[v].pos;
                q = { p.x + 3 + (q.x - p.x) * 0.64f, p.y + 1 + (q.y - p.y) * 0.64f };
            }
            draw->AddText(bold, 15, { p.x + 30, p.y + 3 }, rgb(16, 16, 16), Groups[g].name);
            if (g != openGroup || g == DiagnosticGroup) continue;

            const auto entry = [&](const char *name, int depth, bool active) {
                const ImVec2 a = ImGui::GetCursorScreenPos();
                const float x = a.x + 12 + 18 * depth;
                const bool pressed = ImGui::InvisibleButton(name, { width, 20 });
                const ImU32 line = rgb(150, 150, 150);
                draw->AddLine({ a.x + 8, a.y }, { a.x + 8, a.y + 20 }, line);
                draw->AddLine({ x - 4, a.y + 10 }, { x + 8, a.y + 10 }, line);
                const float w = ImGui::GetFont()->CalcTextSizeA(14, FLT_MAX, 0, name).x;
                if (active) draw->AddRectFilled({ x + 8, a.y + 1 }, { x + 16 + w, a.y + 19 }, Maroon);
                else if (ImGui::IsItemHovered()) draw->AddRectFilled({ x + 8, a.y + 1 }, { x + 16 + w, a.y + 19 }, rgb(230, 224, 224));
                draw->AddText(ImGui::GetFont(), 14, { x + 12, a.y + 2 }, active ? rgb(255, 255, 255) : rgb(20, 20, 20), name);
                return pressed;
            };
            for (size_t i = 0; i < pages().size(); ++i) {
                const Page &q = pages()[i];
                if (q.group != g || (q.available && !q.available(unit))) continue;
                ImGui::PushID(static_cast<int>(i));
                const bool here = page == static_cast<int>(i);
                if (entry(q.name, 0, here && (sub < 0 || !nested(q)))) { page = static_cast<int>(i); sub = -1; }
                // The tables of a function hang below it
                if (here && nested(q)) {
                    for (size_t k = 0; k < q.fields.size(); ++k) {
                        if (q.fields[k].table && entry(q.fields[k].label, 1, sub == static_cast<int>(k))) sub = static_cast<int>(k);
                    }
                }
                ImGui::PopID();
            }
        }
        ImGui::PopStyleVar();
        ImGui::EndChild();
        ImGui::EndChild();
        ImGui::SameLine(0, 4);
    }

    // Has tables next to settings, or more than one table
    static bool nested(const Page &p) {
        const auto count = std::count_if(p.fields.begin(), p.fields.end(), [](const Field &f) { return f.table != nullptr; });
        return count > 0 && p.fields.size() > 1;
    }

    void drawMaps() {
        const float height = ImGui::GetContentRegionAvail().y;
        const Page *p = &pages()[page];
        if (p->available && !p->available(ecu())) {
            go("Mapa principal de ignição");
            p = &pages()[page];
        }
        if (showTree) drawTree(height);

        const Group &group = Groups[p->group];
        const ImU32 ink = rgb(255, 255, 255);
        Settings &s = ecu().settings;
        // A function with settings of its own opens on them, its tables are below it in the tree
        const Field *shownField = nullptr;
        if (nested(*p)) {
            if (sub >= 0 && sub < static_cast<int>(p->fields.size()) && p->fields[sub].table) shownField = &p->fields[sub];
            const bool settings = std::any_of(p->fields.begin(), p->fields.end(), [](const Field &f) { return !f.table; });
            if (shownField == nullptr && !settings) {
                for (size_t k = p->fields.size(); k-- > 0;) if (p->fields[k].table) sub = static_cast<int>(k);
                shownField = &p->fields[sub];
            }
        }
        else if (p->fields.size() == 1 && p->fields[0].table) shownField = &p->fields[0];
        EcuTable *table = shownField ? &(s.*shownField->table) : nullptr;
        const bool solid = table != nullptr && table->rowCount() > 1;

        const float total = ImGui::GetContentRegionAvail().x;
        const float help = showHelp ? 210.0f : 0.0f;
        const float graph = (showGraph && solid) ? 0.36f * (total - help) : 0.0f;
        std::string title = p->name;
        if (solid) title = "MAP x RPM - " + title;
        else if (shownField && nested(*p)) title += std::string(" - ") + shownField->label;
        const Shown units = shownField ? shown(*shownField) : Shown { 1, "", "", 1 };
        const char *unit = !shownField ? "" : (shownField->kind != Kind::Pulse) ? units.unit
            : (fuelUnit == 0) ? "ms" : (fuelUnit == 1) ? "%DC" : "lb/h";

        ImGui::PushStyleColor(ImGuiCol_ChildBg, Sheet);
        ImGui::BeginChild("page", { total - graph - help - (graph > 0 ? 4.0f : 0.0f) - (help > 0 ? 4.0f : 0.0f), height });
        titleBar(title.c_str(), group.color, ink, unit);
        ImGui::BeginChild("body", { 0, 0 }, ImGuiChildFlags_AlwaysUseWindowPadding);
        if (!s.active && p->group < 7) {
            ImGui::TextColored(color(rgb(180, 0, 0)), "O motor usa a ECU original. Clique em \"ECU original\" na aba Início para usar estes mapas.");
        }
        if (table == nullptr || solid) drawExtra(p->extra, true);
        if (table == nullptr) {
            // Boxes in columns, filled from the left
            const float space = ImGui::GetContentRegionAvail().x;
            const int count = std::max(1, std::min(3, static_cast<int>(space / 240)));
            const float width = std::min((space - 6.0f * (count - 1)) / count, 290.0f);
            std::vector<const Field *> settings;
            for (const Field &f : p->fields) if (!f.table) settings.push_back(&f);
            const size_t each = (settings.size() + count - 1) / count;
            for (size_t i = 0; i < settings.size();) {
                size_t end = std::min(i + each, settings.size());
                // A value stays below the switch it belongs to
                if (end < settings.size() && settings[end - 1]->flag != nullptr && settings[end]->number != nullptr) ++end;
                if (i > 0) ImGui::SameLine(0, 6);
                ImGui::BeginGroup();
                for (; i < end; ++i) drawField(*settings[i], width);
                ImGui::EndGroup();
            }
            if (p->extra != Extra::Correction) command = NoCommand;
            drawExtra(p->extra, false);
        }
        else if (solid) editTable(*table, *shownField);
        else {
            editTable(*table, *shownField);
            ImGui::Dummy({ 0, 54 });
            if (showGraph) {
                titleBar(title.c_str(), group.color, ink);
                curve(*table, *shownField, std::max(ImGui::GetContentRegionAvail().y - 4, 160.0f));
            }
        }
        if (!ImGui::IsAnyItemActive()) numberHeld = false;
        ImGui::EndChild();
        ImGui::EndChild();
        ImGui::PopStyleColor();

        if (graph > 0) {
            ImGui::SameLine(0, 4);
            ImGui::BeginChild("graph", { graph, height });
            std::vector<double> scales;
            for (double speed : table->columns) scales.push_back(shownField->kind == Kind::Pulse ? pulseScale(speed) : units.scale);
            surface(*table, { graph, height }, scales, title.c_str(), group.color, ink);
            ImGui::EndChild();
        }
        if (help > 0) {
            ImGui::SameLine(0, 4);
            ImGui::PushStyleColor(ImGuiCol_ChildBg, rgb(255, 255, 255));
            ImGui::BeginChild("help", { help, height }, ImGuiChildFlags_Borders);
            ImGui::PushFont(bold);
            ImGui::TextUnformatted("Ajuda");
            ImGui::Spacing();
            ImGui::TextWrapped("%s", p->name);
            ImGui::PopFont();
            ImGui::PushFont(nullptr, 14);
            ImGui::TextWrapped("%s", p->help);
            if (table != nullptr) {
                ImGui::Spacing();
                ImGui::PushStyleColor(ImGuiCol_Text, rgb(90, 90, 90));
                ImGui::TextWrapped("+ e -: ajuste (Ctrl rápido, Shift fino)\nA: somar   M: multiplicar\nEspaço: preencher\nI, H, V: interpolar\nG: suavizar\n"
                    "S: ir ao ponto do motor\nCtrl+C e Ctrl+V: copiar e colar\n\nVermelho: selecionado\nAmarelo: ponto em uso");
                ImGui::PopStyleColor();
            }
            ImGui::PopFont();
            ImGui::EndChild();
            ImGui::PopStyleColor();
        }
    }

    void drawExtra(Extra extra, bool before) {
        Ecu &unit = ecu();
        Settings &s = unit.settings;
        const Ecu::Channels &c = unit.channels();
        if (before) {
            if (extra == Extra::FuelMode) {
                for (const bool map : { false, true }) {
                    const bool now = s.fuelMode == Ecu::FuelMode::Map;
                    if (ImGui::RadioButton(map ? "Mapa em ms" : "Automática (alvo da sonda)", now == map) && now != map) {
                        remember();
                        s.fuelMode = map ? Ecu::FuelMode::Map : Ecu::FuelMode::Lambda;
                    }
                    ImGui::SameLine();
                }
                ImGui::SameLine(0, 16);
                if (ImGui::Button("Preencher com o aprendido", { 0, 26 })) fillLearnt();
                ImGui::SameLine();
                ImGui::Text("visto: %.0f%%", 100 * unit.learntShare());
            }
            return;
        }
        ImGui::Spacing();
        if (extra == Extra::ClosedLoop) {
            ImGui::Text("Sonda %.2f   alvo %.2f   correção %+.1f%%", c.lambda * lambdaScale(), c.lambdaTarget * lambdaScale(), c.fuelCorrection);
        }
        else if (extra == Extra::Injectors) {
            ImGui::Text("Abertura agora: %.0f%%", c.duty);
            ImGui::Text("Bico deste motor: %.0f cc/min (estimado pelo simulador)", unit.factoryInjectorFlow());
        }
        else if (extra == Extra::Knock) {
            ImGui::Text("Ponto %.1f°   retirado %.1f°   batidas por segundo %.1f", c.advance, std::fmax(c.knockRetard, 0.0), c.knocks);
        }
        else if (extra == Extra::Temperature) {
            ImGui::Text("Motor %.0f °C   ar %.0f °C   ventilador 1 %s   ventilador 2 %s", c.engineTemperature, c.airTemperature,
                c.fan1 ? "ligado" : "desligado", c.fan2 ? "ligado" : "desligado");
            if (ImGui::Button("Motor frio (15 °C)")) simulator->getThermal().temperature = 15;
            ImGui::SameLine();
            if (ImGui::Button("Motor quente (90 °C)")) simulator->getThermal().temperature = EngineThermal::Warm;
        }
        else if (extra == Extra::Alerts) {
            for (int i = 0; i < IM_ARRAYSIZE(AlertNames); ++i) {
                if (c.alerts & (1 << i)) ImGui::TextColored(color(rgb(200, 0, 0)), "ALERTA: %s", AlertNames[i]);
            }
            if (ImGui::Button("Limpar alertas")) unit.clearAlerts();
        }
        else if (extra == Extra::Units) {
            const auto radio = [&](const char *caption, int *value, std::initializer_list<const char *> names) {
                openBox(caption, 230);
                int i = 0;
                for (const char *name : names) { if (ImGui::RadioButton(name, *value == i)) *value = i; ++i; }
                closeBox();
                ImGui::SameLine(0, 6);
            };
            int mixture = afr;
            radio("Pressão", &pressureUnit, { "bar", "psi", "kPa" });
            radio("Sonda", &mixture, { "Lambda", "AFR gasolina" });
            radio("Mapa de injeção (F6)", &fuelUnit, { "ms", "%DC (abertura dos bicos)", "lb/h (vazão)" });
            afr = mixture != 0;
            ImGui::NewLine();
        }
        else if (extra == Extra::Engine) drawEngine();
        else if (extra == Extra::Diagnostic) drawDiagnostic();
        else if (extra == Extra::Correction) drawCorrection();
    }

    void drawEngine() {
        Engine *engine = simulator->getEngine();
        const auto line = [](const char *name, const std::string &value) {
            ImGui::TextUnformatted(name);
            ImGui::SameLine(290);
            ImGui::TextUnformatted(value.c_str());
        };
        line("Motor", engineName);
        line("Cilindros", std::to_string(engine->getCylinderCount()));
        line("Cilindrada", format("%.0f cc", engine->getDisplacement() * 1E6));
        line("Alimentação", !unitInjection() ? "Carburador" : engine->hasDirectInjection() ? "Injeção direta" : "Injeção sequencial no duto");
        line("Sobrealimentação", engine->getChargerCount() == 0 ? "Aspirado" : std::to_string(engine->getChargerCount()) + " compressor(es)");
        line("Comando variável", ecu().hasPhasers() ? "Fase" : ecu().hasCamSwitch() ? "Troca de perfil" : "Não");
        line("Marchas", std::to_string(simulator->getTransmission()->getGearCount()));
    }
    bool unitInjection() { return ecu().hasInjection(); }

    void drawDiagnostic() {
        const Ecu::Channels &c = ecu().channels();
        const Settings &s = ecu().settings;
        struct Line { const char *name; std::string value; const char *unit; bool good; };
        const auto block = [&](const char *title, ImU32 back, ImU32 ink, const std::vector<Line> &lines, float width) {
            const ImVec2 p = ImGui::GetCursorScreenPos();
            const float rowHeight = 22, height = 24 + rowHeight * lines.size();
            ImGui::Dummy({ width, height });
            ImDrawList *draw = ImGui::GetWindowDrawList();
            draw->AddRectFilled(p, { p.x + width, p.y + height }, rgb(0, 0, 0));
            draw->AddRectFilled(p, { p.x + width, p.y + 24 }, back);
            draw->AddText(bold, 16, { p.x + 6, p.y + 3 }, ink, title);
            for (size_t i = 0; i < lines.size(); ++i) {
                const float y = p.y + 24 + i * rowHeight;
                if (i % 2) draw->AddRectFilled({ p.x, y }, { p.x + width, y + rowHeight }, rgb(58, 58, 58));
                draw->AddRectFilled({ p.x + 7, y + 5 }, { p.x + 19, y + 17 }, lines[i].good ? rgb(40, 190, 30) : rgb(150, 150, 150), 2);
                draw->AddText({ p.x + 28, y + 2 }, rgb(255, 255, 255), lines[i].name);
                const float x = p.x + width - 62 - ImGui::CalcTextSize(lines[i].value.c_str()).x;
                draw->AddText({ x, y + 2 }, rgb(255, 255, 255), lines[i].value.c_str());
                draw->AddText({ p.x + width - 54, y + 2 }, rgb(200, 200, 200), lines[i].unit);
            }
            draw->AddRect(p, { p.x + width, p.y + height }, back, 0, 2);
        };
        const float width = clampf((ImGui::GetContentRegionAvail().x - 10) / 2, 280.0f, 420.0f);
        const bool runs = c.speed > 100;
        ImGui::BeginGroup();
        block("Diagnóstico", rgb(62, 160, 0), rgb(255, 255, 255), {
            { "Modo do motor", ModeNames[static_cast<int>(c.mode)], "", runs }, { "RPM", format("%.0f", c.speed), "RPM", runs },
            { "MAP", format(pressureFormat(), (c.map - Atmosphere) * pressureScale()), pressureName(), true },
            { "Temp. do motor", format("%.0f", c.engineTemperature), "°C", true }, { "Temp. do ar", format("%.0f", c.airTemperature), "°C", true },
            { "Tensão da bateria", format("%.1f", c.battery), "V", true }, { "TPS", format("%.0f", c.throttle), "%", true },
            { "Ponto de ignição", format("%.1f", c.advance), "°", runs }, { "Tempo de injeção", format("%.3f", c.pulse), "ms", c.pulse > 0 },
            { "Abertura dos bicos", format("%.0f", c.duty), "%", c.pulse > 0 }, { "Sonda", format("%.2f", c.lambda * lambdaScale()), afr ? "AFR" : "lam.", c.lambda > 0 },
            { "Alvo da sonda", format("%.2f", c.lambdaTarget * lambdaScale()), afr ? "AFR" : "lam.", true },
            { "Correção da sonda", format("%+.1f", c.fuelCorrection), "%", s.closedLoop && s.fuelMode == Ecu::FuelMode::Map },
            { "Soma das correções", format("%+.1f", c.compensation), "%", true }, { "Marcha", c.gear < 0 ? "N" : std::to_string(c.gear + 1), "", c.gear >= 0 },
            { "Detonação", format("%.1f", c.knocks), "/s", true } }, width);
        ImGui::EndGroup();
        ImGui::SameLine(0, 10);
        ImGui::BeginGroup();
        block("Saídas", rgb(0, 0, 255), rgb(255, 255, 255), {
            { "Eletroventilador 1", c.fan1 ? "ligado" : "deslig.", "", c.fan1 }, { "Eletroventilador 2", c.fan2 ? "ligado" : "deslig.", "", c.fan2 },
            { "Ar-condicionado", s.airConditioning ? "ligado" : "deslig.", "", s.airConditioning }, { "Nitro", format("%.0f", c.nitrous), "%", c.nitrous > 0 },
            { "Alvo da wastegate", format(pressureFormat(), c.boostTarget * pressureScale()), pressureName(), ecu().hasCharger() },
            { "Comando de admissão", format("%.1f", c.intakeCam), "°", ecu().hasPhasers() }, { "Comando de escape", format("%.1f", c.exhaustCam), "°", ecu().hasPhasers() },
            { "Corte de combustível", c.fuelCut ? "sim" : "não", "", c.fuelCut } }, width);
        ImGui::Spacing();
        std::vector<Line> alerts;
        for (int i = 0; i < IM_ARRAYSIZE(AlertNames); ++i) alerts.push_back({ AlertNames[i], (c.alerts & (1 << i)) ? "ALERTA" : "ok", "", !(c.alerts & (1 << i)) });
        block("Alertas", rgb(255, 128, 0), rgb(0, 0, 0), alerts, width);
        ImGui::EndGroup();
    }

    // Mean error of the probe in every cell of the map, from the log
    void drawCorrection() {
        Settings &s = ecu().settings;
        EcuTable &fuel = s.fuel;
        correction.initialize(fuel.columns, fuel.rows);
        std::vector<int> counts(fuel.values.size(), 0);
        std::vector<double> sums(fuel.values.size(), 0.0);
        for (size_t k = 15; k < log.size(); ++k) {
            const Log &l = log[k];
            // Steady for half a second and burning
            if (std::abs(l.throttle - log[k - 15].throttle) > 3 || l.pulse <= 0 || l.lambda < 0.5 || l.lambda > 1.6 || l.speed < 400) continue;
            const EcuTable::Weights w = fuel.locate(l.speed, l.map);
            const int row = clampIndex(w.row + (w.y > 0.5), fuel.rowCount()), at = clampIndex(w.column + (w.x > 0.5), fuel.columnCount());
            sums[row * fuel.columnCount() + at] += 100 * (l.lambda / l.target - 1);
            ++counts[row * fuel.columnCount() + at];
        }
        int filled = 0;
        for (size_t i = 0; i < sums.size(); ++i) {
            if (counts[i] < 5) counts[i] = 0;
            if (counts[i] > 0) { correction.values[i] = clamp(sums[i] / counts[i], -25.0, 25.0); ++filled; }
        }
        const bool usable = filled > 0 && s.active && s.fuelMode == Ecu::FuelMode::Map;
        ImGui::BeginDisabled(!usable);
        if (ImGui::Button("Aplicar ao mapa de injeção", { 0, 28 })) {
            remember();
            const double dead = s.deadTime.sample(Ecu::ReferenceVoltage);
            for (size_t i = 0; i < sums.size(); ++i) {
                if (counts[i] > 0) fuel.values[i] += std::fmax(fuel.values[i] - dead, 0.0) * correction.values[i] / 100;
            }
            log.clear();
            say("Mapa corrigido em " + std::to_string(filled) + " células");
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (usable) ImGui::Text("%d células com leitura", filled);
        else ImGui::TextUnformatted("Precisa da ECU ativa no modo mapa e de leituras no datalogger");
        Field f = table("Correção", nullptr, "%", 0.1, "%.1f");
        editTable(correction, f, true, &counts);
    }

    // ---- Dynamometer: instruments of a workshop

    void frame(ImDrawList *draw, ImVec2 a, ImVec2 b) {
        draw->AddRectFilled(a, b, rgb(8, 9, 8), 9);
        draw->AddRect(a, b, rgb(168, 148, 88), 9.0f, 2.0f);
    }

    void bar(ImDrawList *draw, ImVec2 a, ImVec2 size, const char *name, const char *unit,
        double value, double low, double high, const char *f, ImU32 c, double peak = -1)
    {
        frame(draw, a, { a.x + size.x, a.y + size.y });
        const float cx = a.x + size.x / 2;
        centered(draw, { cx, a.y + 14 }, Ink, name, 15);
        centered(draw, { cx, a.y + 29 }, Faint, unit, 13);
        const float top = a.y + 46, bottom = a.y + size.y - 40;
        const auto y = [&](double v) { return bottom - static_cast<float>(clamp((v - low) / (high - low))) * (bottom - top); };
        const double step = niceStep(high - low, 5);
        for (double v = std::ceil(low / step) * step; v <= high + 1E-9; v += step) {
            const std::string t = format((step < 1) ? "%.2f" : "%.0f", v);
            const ImVec2 s = ImGui::GetFont()->CalcTextSizeA(12, FLT_MAX, 0, t.c_str());
            draw->AddText(ImGui::GetFont(), 12, { cx - 8 - s.x, y(v) - 7 }, Ink, t.c_str());
            draw->AddLine({ cx - 5, y(v) }, { cx + 1, y(v) }, Ink);
        }
        draw->AddRectFilled({ cx + 4, top }, { cx + 20, bottom }, rgb(26, 28, 26));
        draw->AddRectFilled({ cx + 4, y(value) }, { cx + 20, bottom }, c);
        if (peak > low) draw->AddLine({ cx + 2, y(peak) }, { cx + 24, y(peak) }, Live, 2);
        drawDigits(draw, { a.x + size.x - 14, a.y + size.y - 28 }, 17, format(f, value).c_str(), c);
    }

    void clock(ImDrawList *draw, ImVec2 center, float radius, const char *name, double value, double high,
        double red, double divisor, const char *f)
    {
        draw->AddCircleFilled(center, radius, rgb(8, 9, 8), 64);
        draw->AddCircle(center, radius, rgb(168, 148, 88), 64, 3);
        const auto at = [&](double v, float r) {
            const double angle = constants::pi * (0.78 + 1.44 * clamp(v / high));
            return ImVec2(center.x + r * static_cast<float>(std::cos(angle)), center.y + r * static_cast<float>(std::sin(angle)));
        };
        const double step = niceStep(high, 8);
        for (double v = 0; v <= high + 1E-6; v += step / 5) draw->AddLine(at(v, radius * 0.88f), at(v, radius * 0.93f), Faint);
        for (double v = 0; v <= high + 1E-6; v += step) {
            const bool hot = red > 0 && v >= red;
            draw->AddLine(at(v, radius * 0.8f), at(v, radius * 0.93f), hot ? LedRed : Ink, 2);
            centered(draw, at(v, radius * 0.66f), hot ? LedRed : Ink, format("%.0f", v / divisor).c_str(), radius * 0.14f);
        }
        centered(draw, { center.x, center.y + radius * 0.26f }, Faint, name, radius * 0.125f);
        draw->AddLine(center, at(value, radius * 0.86f), rgb(255, 120, 30), 3);
        draw->AddCircleFilled(center, radius * 0.07f, rgb(190, 190, 190));
        const std::string text = format(f, value);
        drawDigits(draw, { center.x + 0.36f * radius * text.size() / 2.6f, center.y + radius * 0.48f }, radius * 0.24f, text.c_str(), LedGreen);
    }

    void displays(ImDrawList *draw, ImVec2 a, ImVec2 size, const std::vector<std::pair<const char *, std::string>> &values,
        ImU32 c = LedGreen)
    {
        frame(draw, a, { a.x + size.x, a.y + size.y });
        const float w = size.x / values.size();
        for (size_t i = 0; i < values.size(); ++i) {
            const float x = a.x + i * w;
            centered(draw, { x + w / 2, a.y + 14 }, Ink, values[i].first, 13);
            const std::string &v = values[i].second;
            int digits = 0;
            for (char k : v) digits += (k != '.');
            drawDigits(draw, { x + w / 2 + digits * 8.0f - 3, a.y + 30 }, 20, v.c_str(), c);
        }
    }

    void drawDyno() {
        DynoSession &dyno = *session;
        const Ecu::Channels &live = ecu().channels();
        const DynoSession::Channels &now = dyno.channels();
        ImDrawList *draw = ImGui::GetWindowDrawList();
        const ImVec2 o = ImGui::GetCursorScreenPos(), space = ImGui::GetContentRegionAvail();
        draw->AddRectFilled(o, { o.x + space.x, o.y + space.y }, rgb(188, 196, 186), 4);

        // Scales follow the strongest run
        double mostPower = 100, mostTorque = 15, bestPower = -1, bestTorque = -1;
        for (const DynoSession::Run &run : dyno.runs) {
            for (const DynoSession::Point &p : run.points) {
                bestPower = std::fmax(bestPower, run.enginePower(p) / Horsepower);
                bestTorque = std::fmax(bestTorque, run.torque(p) / KgfM);
            }
        }
        const double guess = 90 * simulator->getEngine()->getDisplacement() * 1E3 * (1 + (ecu().hasCharger() ? 0.8 : 0));
        mostPower = niceStep(1.15 * std::fmax(std::fmax(mostPower, bestPower), guess), 1);
        mostTorque = niceStep(1.15 * std::fmax(std::fmax(mostTorque, bestTorque),
            12 * simulator->getEngine()->getDisplacement() * 1E3 * (1 + (ecu().hasCharger() ? 0.8 : 0))), 1);

        // ---- Instruments
        const float height = 212, gap = 8;
        ImVec2 p = { o.x + gap, o.y + gap };
        const double limit = units::toRpm(simulator->getEngine()->getIgnitionModule()->getRevLimit());
        bar(draw, p, { 92, height }, "Torque", "kgf.m", std::fmax(now.torque / KgfM, 0), 0, mostTorque, "%.1f", LedGreen, bestTorque);
        p.x += 92 + gap;
        bar(draw, p, { 92, height }, "Potência", "cv", std::fmax(now.wheelPower / Horsepower, 0), 0, mostPower, "%.0f", LedRed, bestPower);
        p.x += 92 + gap;
        bar(draw, p, { 92, height }, "Ar/Comb.", "lambda", live.lambda, 0.6, 1.4, "%.2f",
            (live.lambda > 1.1 || live.lambda < 0.72) ? LedRed : LedGreen);
        p.x += 92 + gap;
        const float r = height / 2;
        clock(draw, { p.x + r, p.y + r }, r, "km/h", now.road, 320, 0, 1, "%.0f");
        p.x += height + gap;
        clock(draw, { p.x + r, p.y + r }, r, "RPM x1000", live.speed, std::ceil(1.12 * limit / 1000) * 1000, limit, 1000, "%.0f");
        p.x += height + gap;

        const float rest = std::max(o.x + space.x - gap - p.x, 330.0f);
        displays(draw, p, { rest, 64 }, {
            { "Rotação", format("%.0f", live.speed) }, { "MAP (bar)", format("%.2f", live.map) },
            { "Ponto (°)", format("%.1f", live.advance) }, { "Injeção (ms)", format("%.2f", live.pulse) } });
        const double factor = DynoSession::correctionFactor(dyno.settings.standard, dyno.weather);
        displays(draw, { p.x, p.y + 72 }, { rest, 64 }, {
            { "Pres. (kPa)", format("%.1f", dyno.weather.pressure) }, { "Temp. (°C)", format("%.1f", dyno.weather.temperature) },
            { "Umidade (%)", format("%.0f", dyno.weather.humidity) }, { "Correção", format("%.3f", factor) } });
        const ImVec2 q = { p.x, p.y + 144 };
        frame(draw, q, { q.x + rest, q.y + height - 144 });
        draw->AddText({ q.x + 12, q.y + 8 }, Ink, "Ensaio");
        const ImVec2 b0 = { q.x + 12, q.y + 32 }, b1 = { q.x + rest - 12, q.y + 54 };
        draw->AddRectFilled(b0, b1, rgb(96, 100, 104));
        draw->AddRectFilled(b0, { b0.x + (b1.x - b0.x) * static_cast<float>(clamp(dyno.progress())), b1.y }, rgb(38, 60, 210));

        // ---- Graphs at the left, the test at the right
        const float y = o.y + height + 2 * gap, strip = 26, panel = 336;
        const float bottom = o.y + space.y - strip - gap;
        ImGui::SetCursorScreenPos({ o.x + gap, y });
        ImGui::PushStyleColor(ImGuiCol_ChildBg, Panel);
        ImGui::BeginChild("graphs", { space.x - panel - 3 * gap, bottom - y }, ImGuiChildFlags_Borders);
        drawGraphs(dyno);
        ImGui::EndChild();
        ImGui::SetCursorScreenPos({ o.x + space.x - panel - gap, y });
        ImGui::BeginChild("test", { panel, bottom - y }, ImGuiChildFlags_Borders);
        drawTest(dyno);
        ImGui::EndChild();
        ImGui::PopStyleColor();

        draw->AddRectFilled({ o.x, o.y + space.y - strip }, { o.x + space.x, o.y + space.y }, rgb(250, 244, 160), 2);
        centered(draw, { o.x + space.x / 2, o.y + space.y - strip / 2 }, rgb(20, 20, 20), dyno.status().c_str());
        ImGui::SetCursorScreenPos({ o.x, o.y + space.y });
        ImGui::Dummy({ 0, 0 });
    }

    static ImVec4 runColor(size_t i) {
        static const ImU32 colors[] = {
            rgb(255, 84, 70), rgb(80, 170, 255), rgb(90, 220, 110), rgb(255, 196, 50), rgb(210, 120, 255), rgb(70, 225, 215) };
        return color(colors[i % IM_ARRAYSIZE(colors)]);
    }

    void drawGraphs(DynoSession &dyno) {
        ImGui::TextUnformatted("Potência:");
        ImGui::SameLine();
        if (ImGui::RadioButton("motor", !atWheels)) atWheels = false;
        ImGui::SameLine();
        if (ImGui::RadioButton("roda", atWheels)) atWheels = true;
        ImGui::SameLine(0, 24);
        ImGui::TextUnformatted("Eixo:");
        ImGui::SameLine();
        if (ImGui::RadioButton("rpm", !overRoad)) overRoad = false;
        ImGui::SameLine();
        if (ImGui::RadioButton("km/h", overRoad)) overRoad = true;
        ImGui::SameLine(0, 24);
        ImGui::TextColored(color(Faint), "linha grossa: potência (cv)   linha fina: torque (kgf.m)");

        double low = 1E9, high = 0, power = 50, torque = 10, boost = 0.2;
        const auto x = [&](const DynoSession::Point &p) { return overRoad ? p.road : p.speed; };
        const auto shownPower = [&](const DynoSession::Run &r, const DynoSession::Point &p) {
            return (atWheels ? r.wheelPower(p) : r.enginePower(p)) / Horsepower;
        };
        for (const DynoSession::Run &run : dyno.runs) {
            if (!run.visible || (overRoad && run.brake)) continue;
            for (const DynoSession::Point &p : run.points) {
                low = std::fmin(low, x(p));
                high = std::fmax(high, x(p));
                power = std::fmax(power, shownPower(run, p));
                torque = std::fmax(torque, run.torque(p) / KgfM);
                boost = std::fmax(boost, p.boost);
            }
        }
        if (low >= high) { low = overRoad ? 40 : dyno.settings.startSpeed; high = overRoad ? 200 : dyno.settings.endSpeed; }

        const float space = ImGui::GetContentRegionAvail().y;
        const auto lines = [&](auto &&draw) {
            for (size_t i = 0; i < dyno.runs.size(); ++i) {
                if (dyno.runs[i].visible && !(overRoad && dyno.runs[i].brake)) draw(dyno.runs[i], i);
            }
        };
        std::vector<double> xs, ys;
        const auto plot = [&](const char *name, const DynoSession::Run &run, size_t i, float weight, float alpha, auto &&value) {
            xs.clear();
            ys.clear();
            for (const DynoSession::Point &p : run.points) { xs.push_back(x(p)); ys.push_back(value(p)); }
            ImPlotSpec spec;
            spec.LineColor = runColor(i);
            spec.LineColor.w = alpha;
            spec.LineWeight = weight;
            ImPlot::PlotLine((std::string(name) + "##" + std::to_string(i)).c_str(), xs.data(), ys.data(), static_cast<int>(xs.size()), spec);
        };
        constexpr ImPlotFlags flags = ImPlotFlags_NoLegend | ImPlotFlags_NoMenus;
        if (ImPlot::BeginPlot("##power", { -1, space * 0.68f }, flags)) {
            ImPlot::SetupAxis(ImAxis_X1, nullptr);
            ImPlot::SetupAxis(ImAxis_Y1, "cv");
            ImPlot::SetupAxis(ImAxis_Y2, "kgf.m", ImPlotAxisFlags_AuxDefault);
            ImPlot::SetupAxisLimits(ImAxis_X1, low, high, ImPlotCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 1.12 * power, ImPlotCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y2, 0, 1.3 * torque, ImPlotCond_Always);
            lines([&](const DynoSession::Run &run, size_t i) {
                ImPlot::SetAxes(ImAxis_X1, ImAxis_Y1);
                plot("P", run, i, 3, 1, [&](const DynoSession::Point &p) { return shownPower(run, p); });
                const auto best = std::max_element(run.points.begin(), run.points.end(),
                    [&](const auto &a, const auto &b) { return shownPower(run, a) < shownPower(run, b); });
                ImPlot::Annotation(x(*best), shownPower(run, *best), runColor(i), { -14, -12 }, true, "%.0f cv", shownPower(run, *best));
                ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
                plot("T", run, i, 1.4f, 0.9f, [&](const DynoSession::Point &p) { return run.torque(p) / KgfM; });
                const auto most = std::max_element(run.points.begin(), run.points.end(),
                    [](const auto &a, const auto &b) { return a.torque < b.torque; });
                ImPlot::Annotation(x(*most), run.torque(*most) / KgfM, runColor(i), { 14, 14 }, true, "%.1f", run.torque(*most) / KgfM);
            });
            if (ImPlot::IsPlotHovered() && !dyno.runs.empty()) {
                const double at = ImPlot::GetPlotMousePos(ImAxis_X1, ImAxis_Y1).x;
                ImGui::BeginTooltip();
                ImGui::Text(overRoad ? "%.0f km/h" : "%.0f rpm", at);
                lines([&](const DynoSession::Run &run, size_t i) {
                    const auto near = std::min_element(run.points.begin(), run.points.end(),
                        [&](const auto &a, const auto &b) { return std::abs(x(a) - at) < std::abs(x(b) - at); });
                    ImGui::TextColored(runColor(i), "%.1f cv   %.1f kgf.m   lambda %.2f   %.2f bar   %.1f°",
                        shownPower(run, *near), run.torque(*near) / KgfM, near->lambda, near->boost, near->advance);
                });
                ImGui::EndTooltip();
            }
            ImPlot::EndPlot();
        }
        if (ImPlot::BeginPlot("##mix", { -1, -1 }, flags)) {
            ImPlot::SetupAxis(ImAxis_X1, overRoad ? "km/h" : "rpm");
            ImPlot::SetupAxis(ImAxis_Y1, "lambda");
            ImPlot::SetupAxis(ImAxis_Y2, "bar", ImPlotAxisFlags_AuxDefault);
            ImPlot::SetupAxisLimits(ImAxis_X1, low, high, ImPlotCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, 0.65, 1.15, ImPlotCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y2, -0.2, 1.3 * boost, ImPlotCond_Always);
            lines([&](const DynoSession::Run &run, size_t i) {
                ImPlot::SetAxes(ImAxis_X1, ImAxis_Y1);
                plot("L", run, i, 2.2f, 1, [](const DynoSession::Point &p) { return p.lambda; });
                if (!ecu().hasCharger()) return;
                ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
                plot("B", run, i, 1.2f, 0.8f, [](const DynoSession::Point &p) { return p.boost; });
            });
            ImPlot::EndPlot();
        }
    }

    void drawTest(DynoSession &dyno) {
        DynoSession::Settings &s = dyno.settings;
        const bool running = dyno.isRunning();
        ImGui::PushFont(bold);
        ImGui::PushStyleColor(ImGuiCol_Button, color(running ? rgb(190, 40, 36) : rgb(34, 134, 60)));
        if (ImGui::Button(running ? "PARAR" : "INICIAR TESTE", { -1, 38 })) {
            if (running) dyno.stop();
            else dyno.start();
        }
        ImGui::PopStyleColor();
        ImGui::PopFont();

        ImGui::BeginDisabled(running);
        int mode = static_cast<int>(s.mode);
        if (ImGui::RadioButton("Puxada", &mode, 0)) s.mode = DynoSession::Mode::Rollers;
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("Rolo inercial, pé no fundo em uma marcha");
        ImGui::SameLine();
        if (ImGui::RadioButton("Degraus", &mode, 1)) s.mode = DynoSession::Mode::Steps;
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("Freio, mede uma rotação de cada vez no virabrequim");
        ImGui::SameLine();
        if (ImGui::RadioButton("Segurar", &mode, 2)) s.mode = DynoSession::Mode::Hold;
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("Freio, segura uma rotação para acertar o mapa");
        ImGui::EndDisabled();

        const auto field = [&](const char *label, double *value, double step, const char *f) {
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(label);
            ImGui::SameLine(168);
            ImGui::SetNextItemWidth(-1);
            ImGui::PushID(label);
            ImGui::InputDouble("##v", value, step, 5 * step, f);
            ImGui::PopID();
            if (!std::isfinite(*value)) *value = 0;
        };
        if (s.mode == DynoSession::Mode::Hold) {
            field("Rotação (rpm)", &s.holdSpeed, 100, "%.0f");
            float percent = static_cast<float>(100 * s.throttle);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::SliderFloat("##t", &percent, 0, 100, "acelerador %.0f%%")) s.throttle = percent / 100;
        }
        else {
            ImGui::BeginDisabled(running);
            field("De (rpm)", &s.startSpeed, 100, "%.0f");
            field("Até (rpm)", &s.endSpeed, 100, "%.0f");
            if (s.mode == DynoSession::Mode::Steps) field("Degrau (rpm)", &s.stepSize, 50, "%.0f");
            else {
                field("Inércia do rolo (kg)", &s.rollerMass, 50, "%.0f");
                s.rollerMass = clamp(s.rollerMass, 200.0, 10000.0);
                ImGui::AlignTextToFramePadding();
                ImGui::TextUnformatted("Marcha");
                ImGui::SameLine(168);
                ImGui::SetNextItemWidth(-1);
                const std::string current = (s.gear < 0) ? "Automática" : std::to_string(s.gear + 1) + "a";
                if (ImGui::BeginCombo("##gear", current.c_str())) {
                    if (ImGui::Selectable("Automática (perto de 1:1)", s.gear < 0)) s.gear = -1;
                    for (int i = 0; i < simulator->getTransmission()->getGearCount(); ++i) {
                        if (ImGui::Selectable((std::to_string(i + 1) + "a").c_str(), s.gear == i)) s.gear = i;
                    }
                    ImGui::EndCombo();
                }
            }
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted("Correção");
            ImGui::SameLine(168);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::BeginCombo("##standard", DynoSession::standardName(s.standard))) {
                for (int i = 0; i <= static_cast<int>(DynoSession::Standard::JisD1001); ++i) {
                    const auto standard = static_cast<DynoSession::Standard>(i);
                    if (ImGui::Selectable(DynoSession::standardName(standard), s.standard == standard)) s.standard = standard;
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
        }
        if (ImGui::CollapsingHeader("Condições do tempo")) {
            field("Pressão (kPa)", &dyno.weather.pressure, 0.5, "%.1f");
            field("Temperatura (°C)", &dyno.weather.temperature, 1, "%.1f");
            field("Umidade (%)", &dyno.weather.humidity, 5, "%.0f");
            dyno.weather.pressure = clamp(dyno.weather.pressure, 50.0, 110.0);
            dyno.weather.temperature = clamp(dyno.weather.temperature, -30.0, 60.0);
            dyno.weather.humidity = clamp(dyno.weather.humidity, 0.0, 100.0);
        }

        ImGui::Separator();
        int removed = -1;
        for (size_t i = 0; i < dyno.runs.size(); ++i) {
            DynoSession::Run &run = dyno.runs[i];
            ImGui::PushID(static_cast<int>(i));
            ImGui::PushStyleColor(ImGuiCol_CheckMark, runColor(i));
            ImGui::Checkbox("##visible", &run.visible);
            ImGui::PopStyleColor();
            ImGui::SameLine();
            ImGui::TextColored(runColor(i), "%s", run.name.c_str());
            ImGui::SameLine(ImGui::GetContentRegionAvail().x - 58);
            if (ImGui::SmallButton("CSV")) {
                const std::string file = pickFile(true, "csv", "CSV (*.csv)\0*.csv\0");
                if (!file.empty()) say(dyno.exportRun(run, file) ? "Puxada salva" : "Não foi possível salvar");
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("x")) removed = static_cast<int>(i);
            const DynoSession::Point *power = &run.points[0], *torque = &run.points[0];
            for (const DynoSession::Point &p : run.points) {
                if (run.enginePower(p) > run.enginePower(*power)) power = &p;
                if (p.torque > torque->torque) torque = &p;
            }
            ImGui::Text("   %.1f cv a %.0f rpm", run.enginePower(*power) / Horsepower, power->speed);
            ImGui::Text("   %.1f kgf.m a %.0f rpm", run.torque(*torque) / KgfM, torque->speed);
            if (!run.brake) {
                ImGui::TextColored(color(Faint), "   roda %.1f cv, perda %.1f cv", run.wheelPower(*power) / Horsepower,
                    run.factor * power->loss / Horsepower);
            }
            ImGui::PopID();
        }
        if (removed >= 0) dyno.runs.erase(dyno.runs.begin() + removed);
        if (dyno.runs.empty()) ImGui::TextColored(color(Faint), "Nenhum teste ainda");
    }

    // ---- Logger

    void saveLog() {
        const std::string name = pickFile(true, "csv", "CSV (*.csv)\0*.csv\0");
        if (name.empty()) return;
        std::ofstream out(name);
        out << "s,rpm,throttle %,MAP bar,lambda,target,advance deg,knock retard deg,pulse ms,duty %\n";
        for (const Log &l : log) {
            out << l.time << ',' << l.speed << ',' << l.throttle << ',' << l.map << ',' << l.lambda << ','
                << l.target << ',' << l.advance << ',' << l.knock << ',' << l.pulse << ',' << l.duty << '\n';
        }
        out.close();
        say(out.fail() ? "Não foi possível salvar" : "Log salvo");
    }

    void drawLogRibbon() {
        constexpr ImU32 blue = rgb(30, 110, 190), red = rgb(200, 26, 32), green = rgb(48, 150, 30), grey = rgb(120, 124, 130);
        int hit;
        ImGui::BeginChild("ribbon", { 0, 98 }, 0, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        const ImVec2 o = ImGui::GetWindowPos(), z = ImGui::GetWindowSize();
        ImGui::GetWindowDrawList()->AddRectFilled(o, { o.x + z.x, o.y + z.y }, rgb(248, 248, 248));
        ImGui::SetCursorPos({ 6, 3 });
        ribbonGroup("Arquivos", [&] { if (big("Salvar CSV", red, "import")) saveLog(); });
        ribbonGroup("Edição", [&] { if (big("Seguir cursor", grey, "log", followLog)) followLog = !followLog; });
        ribbonGroup("Sobreposição", [&] {
            if (ecu().hasInjection() && big("Correção da sonda", green, "grid")) { go("Correção pela sonda (datalogger)"); tab = TabMap; }
        });
        ribbonGroup("Zoom", [&] {
            column({ "Mais zoom", "Menos zoom", "Tudo" }, { blue, blue, blue }, &hit);
            if (hit == 0) logSpan = std::fmax(logSpan / 2, 3.75);
            if (hit == 1) logSpan = std::fmin(logSpan * 2, 60.0);
            if (hit == 2) logSpan = 60;
        });
        ribbonGroup("Datalogger", [&] {
            column({ "Iniciar log", "Parar log", "Apagar memória" }, { red, grey, green }, &hit);
            if (hit == 0) logging = true;
            if (hit == 1) logging = false;
            if (hit == 2) log.clear();
        });
        ImGui::Dummy({ 0, 0 });
        ImGui::EndChild();
    }

    void drawLog() {
        struct Trace { const char *name, *unit, *format; const float Log::*value; ImU32 c; double low, high; };
        const double limit = units::toRpm(simulator->getEngine()->getIgnitionModule()->getRevLimit());
        double boost = 1.2, pulse = 5;
        for (const Log &l : log) { boost = std::fmax(boost, 1.1 * l.map); pulse = std::fmax(pulse, 1.1 * l.pulse); }
        const Trace traces[] = {
            { "RPM", "RPM", "%.0f", &Log::speed, rgb(20, 130, 20), 0, 1.1 * limit }, { "TPS", "%", "%.0f", &Log::throttle, rgb(40, 60, 220), 0, 105 },
            { "MAP", "bar", "%.2f", &Log::map, rgb(220, 30, 30), 0, boost }, { "Tempo de injeção", "ms", "%.2f", &Log::pulse, rgb(0, 150, 200), 0, pulse },
            { "Abertura dos bicos", "%", "%.0f", &Log::duty, rgb(130, 130, 130), 0, 110 }, { "Ponto de ignição", "°", "%.1f", &Log::advance, rgb(230, 130, 0), -40, 50 },
            { "Sonda", "lambda", "%.2f", &Log::lambda, rgb(150, 0, 170), 0.5, 1.6 }, { "Alvo da sonda", "lambda", "%.2f", &Log::target, rgb(200, 150, 220), 0.5, 1.6 },
            { "Retirado por detonação", "°", "%.1f", &Log::knock, rgb(120, 60, 20), 0, 20 } };

        const std::vector<Log> data(log.begin(), log.end());
        const double end = data.empty() ? 5 : data.back().time;
        const float height = ImGui::GetContentRegionAvail().y, width = ImGui::GetContentRegionAvail().x;
        // The picture first: its cursor picks the values of the list
        const Log *at = data.empty() ? nullptr : &data.back();
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 266);
        ImGui::PushStyleColor(ImGuiCol_ChildBg, rgb(255, 255, 255));
        ImGui::BeginChild("plot", { width - 266, height }, ImGuiChildFlags_Borders);
        ImPlot::PushStyleColor(ImPlotCol_PlotBg, color(rgb(255, 255, 255)));
        ImPlot::PushStyleColor(ImPlotCol_FrameBg, color(rgb(255, 255, 255)));
        ImPlot::PushStyleColor(ImPlotCol_AxisText, color(rgb(20, 20, 20)));
        ImPlot::PushStyleColor(ImPlotCol_AxisGrid, color(rgb(190, 190, 190)));
        if (ImPlot::BeginPlot("##log", { -1, -1 }, ImPlotFlags_NoMenus | ImPlotFlags_NoLegend)) {
            ImPlot::SetupAxis(ImAxis_X1, "Tempo (s)");
            ImPlot::SetupAxis(ImAxis_Y1, nullptr, ImPlotAxisFlags_NoTickLabels);
            ImPlot::SetupAxisLimits(ImAxis_X1, std::fmax(end - logSpan, data.empty() ? 0.0 : static_cast<double>(data.front().time)), std::fmax(end, 1.0), ImPlotCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 1, ImPlotCond_Always);
            std::vector<double> x, y;
            for (const Log &l : data) x.push_back(l.time);
            for (int i = 0; i < IM_ARRAYSIZE(traces); ++i) {
                if (!(shownChannels & (1u << i)) || data.empty()) continue;
                const Trace &t = traces[i];
                y.clear();
                for (const Log &l : data) y.push_back(clamp((l.*(t.value) - t.low) / (t.high - t.low), 0.003, 0.997));
                ImPlotSpec spec;
                spec.LineColor = color(t.c);
                spec.LineWeight = 1.7f;
                ImPlot::PlotLine(t.name, x.data(), y.data(), static_cast<int>(x.size()), spec);
            }
            if (followLog && ImPlot::IsPlotHovered() && !data.empty()) {
                const double time = ImPlot::GetPlotMousePos().x;
                at = &*std::min_element(data.begin(), data.end(), [&](const Log &a, const Log &b) { return std::abs(a.time - time) < std::abs(b.time - time); });
                ImPlotSpec spec;
                spec.LineColor = color(rgb(0, 0, 0));
                const double line = at->time;
                ImPlot::PlotInfLines("##cursor", &line, 1, spec);
            }
            ImPlot::EndPlot();
        }
        ImPlot::PopStyleColor(4);
        ImGui::EndChild();

        ImGui::SetCursorPos({ 0, 0 });
        ImGui::BeginChild("channels", { 262, height }, ImGuiChildFlags_Borders);
        titleBar(at ? (format("%.2f", at->time) + " s").c_str() : "Sem leituras", rgb(80, 80, 80), rgb(255, 255, 255));
        for (int i = 0; i < IM_ARRAYSIZE(traces); ++i) {
            const Trace &t = traces[i];
            bool on = (shownChannels & (1u << i)) != 0;
            ImGui::PushStyleColor(ImGuiCol_CheckMark, t.c);
            if (ImGui::Checkbox(t.name, &on)) shownChannels ^= 1u << i;
            ImGui::PopStyleColor();
            if (at == nullptr) continue;
            const std::string value = format(t.format, at->*(t.value));
            ImGui::SameLine(200 - ImGui::CalcTextSize(value.c_str()).x);
            ImGui::TextColored(color(t.c), "%s", value.c_str());
            ImGui::SameLine(206);
            ImGui::TextUnformatted(t.unit);
        }
        ImGui::EndChild();
        ImGui::PopStyleColor();
    }

    // ---- Real time panel and the controls of the car, on every tab

    void drawBottom(float height) {
        const Ecu::Channels &c = ecu().channels();
        ImDrawList *draw = ImGui::GetWindowDrawList();
        const ImVec2 o = ImGui::GetCursorScreenPos();
        const float width = ImGui::GetContentRegionAvail().x;
        draw->AddRectFilled(o, { o.x + width, o.y + height }, rgb(36, 38, 41));

        // Round tachometer, throttle bar and tiles
        const double limit = units::toRpm(simulator->getEngine()->getIgnitionModule()->getRevLimit());
        const double shiftAt = ecu().settings.active ? ecu().shiftLightSpeed() : 0.96 * limit;
        const double top = std::ceil(1.12 * limit / 1000) * 1000;
        const ImVec2 mid = { o.x + 84, o.y + height / 2 + 6 };
        const float radius = 0.4f * height;
        const auto around = [&](double v, float r) {
            const double angle = constants::pi * (0.75 + 1.5 * clamp(v / top));
            return ImVec2(mid.x + r * static_cast<float>(std::cos(angle)), mid.y + r * static_cast<float>(std::sin(angle)));
        };
        const auto arc = [&](double from, double to, float r, ImU32 c, float thick) {
            for (int i = 0; i < 40; ++i) draw->AddLine(around(from + (to - from) * i / 40, r), around(from + (to - from) * (i + 1) / 40, r), c, thick);
        };
        arc(0, top, 0.8f * radius, rgb(8, 9, 10), 9);
        arc(0, std::fmin(c.speed, top), 0.8f * radius, (c.speed > shiftAt) ? LedRed : rgb(255, 150, 30), 9);
        arc(0, limit, radius * 0.93f, rgb(190, 190, 190), 3);
        arc(limit, top, radius * 0.93f, LedRed, 3);
        for (double v = 0; v <= top + 1; v += 1000) {
            draw->AddLine(around(v, 0.93f * radius), around(v, 1.04f * radius), (v >= limit) ? LedRed : rgb(200, 200, 200), 2);
            centered(draw, around(v, 1.2f * radius), rgb(220, 220, 220), format("%.0f", v / 1000).c_str(), 13);
        }
        const std::string speed = format("%.0f", c.speed);
        const ImVec2 wide = bold->CalcTextSizeA(26, FLT_MAX, 0, speed.c_str());
        draw->AddText(bold, 26, { mid.x - wide.x / 2, mid.y - 17 }, (c.speed > shiftAt) ? LedRed : Ink, speed.c_str());
        centered(draw, { mid.x, mid.y + 0.62f * radius }, Faint, "RPM", 12);
        centered(draw, { mid.x, mid.y + 0.9f * radius }, Faint, "x1000", 12);
        const int gear = simulator->getTransmission()->getGear();
        draw->AddText(bold, 26, { o.x + 148, o.y + height - 34 }, Live, (gear < 0) ? "N" : std::to_string(gear + 1).c_str());

        constexpr ImU32 head = rgb(98, 116, 126);
        const float x = o.x + 176, w = 66;
        draw->AddRectFilled({ x, o.y }, { x + w, o.y + 18 }, head);
        centered(draw, { x + w / 2, o.y + 9 }, rgb(255, 255, 255), "TPS", 13);
        draw->AddRectFilled({ x + 10, o.y + 24 }, { x + 36, o.y + height - 24 }, rgb(0, 0, 0));
        const float full = height - 48;
        draw->AddRectFilled({ x + 10, o.y + 24 + full * (1 - static_cast<float>(clamp(c.throttle / 100))) }, { x + 36, o.y + 24 + full }, rgb(220, 40, 40));
        for (int i = 0; i <= 2; ++i) draw->AddText(ImGui::GetFont(), 12, { x + 40, o.y + 18 + full * i / 2 }, Ink, (i == 0) ? "100" : (i == 1) ? "50" : "0");
        centered(draw, { x + w / 2, o.y + height - 11 }, Ink, format("%.0f %%", c.throttle).c_str(), 14);

        struct Tile { const char *name; std::string value; const char *unit; ImU32 c; };
        const bool off = c.lambda > 0 && std::abs(c.lambda - c.lambdaTarget) > 0.08 && !c.fuelCut;
        const Tile tiles[] = {
            { "MAP", format(pressureFormat(), (c.map - Atmosphere) * pressureScale()), pressureName(), Ink },
            { "Ignição", format("%.1f", c.advance), "°", Ink }, { "T. Inj.", format("%.2f", c.pulse), "ms", Ink },
            { "% Inj.", format("%.0f", c.duty), "%", (c.duty > 90) ? LedRed : Ink },
            { "Sonda", format("%.2f", c.lambda * lambdaScale()), afr ? "AFR" : "\xCE\xBB", off ? LedRed : LedGreen },
            { "Alvo sonda", format("%.2f", c.lambdaTarget * lambdaScale()), afr ? "AFR" : "\xCE\xBB", Ink },
            { "Corr. sonda", format("%+.1f", c.fuelCorrection), "%", Ink }, { "Correções", format("%+.1f", c.compensation), "%", Ink },
            { "T. Motor", format("%.0f", c.engineTemperature), "°C", (c.engineTemperature > 105) ? LedRed : (c.engineTemperature < 60) ? rgb(90, 170, 255) : Ink },
            { "T. Ar", format("%.0f", c.airTemperature), "°C", Ink }, { "Bateria", format("%.1f", c.battery), "V", Ink },
            { "Detonação", format("%.1f", std::fmax(c.knockRetard, 0.0)), "°", (c.knockRetard > 0.5) ? LedRed : Ink },
            { "Alvo boost", ecu().hasCharger() ? format(pressureFormat(), c.boostTarget * pressureScale()) : "- - -", pressureName(), Ink },
            { "Nitro", format("%.0f", c.nitrous), "%", (c.nitrous > 0) ? Live : Ink },
            { "Corte", c.fuelCut ? "SIM" : "não", "", c.fuelCut ? LedRed : Ink },
            { "Alertas", c.alerts ? "VER" : "ok", "", c.alerts ? LedRed : Ink } };
        const float tw = 92, th = height / 4;
        for (int i = 0; i < IM_ARRAYSIZE(tiles); ++i) {
            const ImVec2 a = { x + w + 3 + (i / 4) * tw, o.y + (i % 4) * th };
            draw->AddRectFilled(a, { a.x + tw - 2, a.y + 14 }, head);
            centered(draw, { a.x + tw / 2, a.y + 7 }, rgb(255, 255, 255), tiles[i].name, 12);
            const ImVec2 size = bold->CalcTextSizeA(18, FLT_MAX, 0, tiles[i].value.c_str());
            draw->AddText(bold, 18, { a.x + tw - 26 - size.x, a.y + 14 }, tiles[i].c, tiles[i].value.c_str());
            draw->AddText(ImGui::GetFont(), 12, { a.x + tw - 23, a.y + 19 }, rgb(210, 210, 210), tiles[i].unit);
        }

        // Controls
        const float cx = x + w + 4 * tw + 18;
        ImGui::SetCursorScreenPos({ cx, o.y + 8 });
        ImGui::BeginGroup();
        const bool busy = session->isRunning();
        const bool on = simulator->getEngine()->getIgnitionModule()->m_enabled;
        ImGui::BeginDisabled(busy);
        ImGui::PushStyleColor(ImGuiCol_Button, color(on ? rgb(34, 128, 58) : rgb(86, 90, 98)));
        if (ImGui::Button("IGNIÇÃO", { 80, 34 })) driver.ignition = true;
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::Button("PARTIDA", { 80, 34 });
        driver.starter = !busy && (ImGui::IsItemActive() || startHeld);
        startHeld = false;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Segure para girar o motor");
        ImGui::SameLine();
        if (ImGui::Button("- M", { 40, 34 })) driver.gearChange = -1;
        ImGui::SameLine();
        if (ImGui::Button("M +", { 40, 34 })) driver.gearChange = 1;
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!ecu().settings.active);
        ImGui::PushStyleColor(ImGuiCol_Button, color(launch ? Accent : rgb(96, 28, 30)));
        ImGui::Button("2-STEP", { 66, 34 });
        ImGui::PopStyleColor();
        // Right click latches it, the mouse is needed for the throttle
        if (ImGui::IsItemClicked(1)) launch = !launch;
        if (ImGui::IsItemActivated()) launch = true;
        if (ImGui::IsItemDeactivated()) launch = false;
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("Segure, ou clique com o botão direito para travar. Precisa da ECU ativa");
        }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, color(burnout ? rgb(226, 120, 0) : rgb(92, 56, 14)));
        if (ImGui::Button("BURNOUT", { 76, 34 })) burnout = !burnout;
        ImGui::PopStyleColor();
        ImGui::EndDisabled();
        ImGui::BeginDisabled(busy);
        float percent = static_cast<float>(100 * driver.throttle);
        ImGui::SetNextItemWidth(std::max(180.0f, std::min(o.x + width - cx - 96, 330.0f)));
        if (ImGui::SliderFloat("##throttle", &percent, 0, 100, "acelerador %.0f%%")) driver.throttle = percent / 100;
        ImGui::SameLine();
        if (ImGui::Button("soltar", { 66, 0 })) driver.throttle = 0;
        ImGui::EndDisabled();
        ImGui::EndGroup();
        ImGui::SetCursorScreenPos({ o.x, o.y + height });
        ImGui::Dummy({ 0, 0 });
    }

    void drawAll() {
        const ImGuiViewport *view = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(view->WorkPos);
        ImGui::SetNextWindowSize(view->WorkSize);
        ImGui::Begin("main", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove
            | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);
        if (simulator == nullptr) {
            ImGui::GetStyle() = light;
            ImGui::TextUnformatted("Nenhum motor carregado com sucesso. Veja error_log.log e recarregue com Enter na janela do simulador.");
            ImGui::End();
            return;
        }

        // ---- Tabs over the ribbon
        ImGui::GetStyle() = light;
        const ImVec2 o = ImGui::GetWindowPos();
        const float width = ImGui::GetWindowWidth();
        ImDrawList *draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(o, { o.x + width, o.y + 26 }, rgb(226, 226, 226));
        ImGui::SetCursorPos({ 0, 0 });
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, { 0, 0 });
        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0);
        ImGui::PushStyleColor(ImGuiCol_Button, rgb(150, 24, 30));
        ImGui::PushStyleColor(ImGuiCol_Text, rgb(255, 255, 255));
        if (ImGui::Button("Arquivo", { 76, 26 })) ImGui::OpenPopup("file");
        ImGui::PopStyleColor(2);
        const char *names[] = { "Início", "Mapa", "Exibir", "Ferramentas", "Dinamômetro", "Datalogger" };
        for (int i = 0; i < IM_ARRAYSIZE(names); ++i) {
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Button, (tab == i) ? rgb(248, 248, 248) : rgb(226, 226, 226));
            ImGui::PushStyleColor(ImGuiCol_Text, (tab == i) ? rgb(150, 24, 30) : rgb(50, 50, 50));
            if (ImGui::Button(names[i], { ImGui::CalcTextSize(names[i]).x + 28, 26 })) tab = i;
            ImGui::PopStyleColor(2);
        }
        ImGui::PopStyleVar(2);
        if (ImGui::BeginPopup("file")) {
            if (ImGui::MenuItem("Novo mapa base")) newMap();
            if (ImGui::MenuItem("Abrir...", "Ctrl+O")) openMap();
            if (ImGui::MenuItem("Salvar", "Ctrl+S")) saveMap(false);
            if (ImGui::MenuItem("Salvar como...")) saveMap(true);
            ImGui::Separator();
            if (ImGui::MenuItem("Importar funções...")) beginImport();
            ImGui::EndPopup();
        }
        if (!ImGui::GetIO().WantTextInput) {
            if (ImGui::IsKeyPressed(ImGuiKey_F1)) showHelp = !showHelp;
            if (ImGui::IsKeyPressed(ImGuiKey_F2)) showTree = !showTree;
            if (ImGui::IsKeyPressed(ImGuiKey_F3)) showGraph = !showGraph;
            if (ImGui::IsKeyPressed(ImGuiKey_F4)) showLive = !showLive;
            if (ImGui::IsKeyPressed(ImGuiKey_F5)) onlyTable();
            if (ImGui::IsKeyPressed(ImGuiKey_F6)) fuelUnit = (fuelUnit + 1) % 3;
            if (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_Z)) undoLast();
            if (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_S)) saveMap(false);
            if (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_O)) openMap();
        }

        ImGui::SetCursorPos({ 0, 26 });
        const bool tuning = tab < TabDyno;
        if (tuning) drawRibbon();
        if (tab == TabLog) drawLogRibbon();
        ImGui::SetCursorPosX(4);
        if (tab == TabDyno) ImGui::GetStyle() = dark;
        const float bottom = (showLive || !tuning) ? 138.0f : 0.0f;
        ImGui::BeginChild("content", { width - 8, ImGui::GetWindowHeight() - ImGui::GetCursorPosY() - bottom - 8 }, 0, ImGuiWindowFlags_NoScrollWithMouse);
        if (tuning) drawMaps();
        else if (tab == TabDyno) drawDyno();
        else drawLog();
        ImGui::EndChild();
        if (bottom > 0) {
            ImGui::GetStyle() = dark;
            ImGui::SetCursorPosX(4);
            drawBottom(bottom);
        }
        ImGui::GetStyle() = light;

        if (messageTime > 0) {
            messageTime -= ImGui::GetIO().DeltaTime;
            const ImVec2 s = ImGui::CalcTextSize(message.c_str());
            const ImVec2 a = { view->WorkPos.x + view->WorkSize.x - s.x - 34, view->WorkPos.y + 8 };
            ImDrawList *front = ImGui::GetForegroundDrawList();
            front->AddRectFilled(a, { a.x + s.x + 24, a.y + s.y + 12 }, rgb(40, 70, 120), 5);
            front->AddText({ a.x + 12, a.y + 6 }, rgb(255, 255, 255), message.c_str());
        }
        ImGui::End();
    }
};

TunerWindow::TunerWindow() : m_state(new State) {
    m_state->session = &m_session;
}

TunerWindow::~TunerWindow() {
    destroy();
}

bool TunerWindow::create() {
    State &s = *m_state;
    if (s.window != nullptr) return true;

    const HINSTANCE instance = GetModuleHandleW(nullptr);
    WNDCLASSEXW type = {};
    type.cbSize = sizeof(type);
    type.style = CS_CLASSDC;
    type.lpfnWndProc = &State::procedure;
    type.hInstance = instance;
    type.hCursor = LoadCursorW(nullptr, MAKEINTRESOURCEW(32512));
    type.lpszClassName = L"EngineSimTuner";
    RegisterClassExW(&type);

    s.window = CreateWindowExW(0, type.lpszClassName, L"Engine Sim | ECU e Dinamômetro", WS_OVERLAPPEDWINDOW,
        60, 40, 1440, 900, nullptr, nullptr, instance, nullptr);
    if (s.window == nullptr) return false;

    RECT area;
    GetClientRect(s.window, &area);
    s.width = area.right;
    s.height = area.bottom;

    DXGI_SWAP_CHAIN_DESC chain = {};
    chain.BufferCount = 2;
    chain.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    chain.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    chain.OutputWindow = s.window;
    chain.SampleDesc.Count = 1;
    chain.Windowed = TRUE;
    chain.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;
    HRESULT made = E_FAIL;
    for (D3D_DRIVER_TYPE driver : { D3D_DRIVER_TYPE_HARDWARE, D3D_DRIVER_TYPE_WARP }) {
        made = D3D11CreateDeviceAndSwapChain(nullptr, driver, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION,
            &chain, &s.chain, &s.device, nullptr, &s.context);
        if (SUCCEEDED(made)) break;
    }
    if (FAILED(made)) {
        DestroyWindow(s.window);
        s.window = nullptr;
        return false;
    }
    s.createTarget();

    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.IniFilename = nullptr;
    const auto font = [&](const char *file) -> ImFont * {
        return std::ifstream(file).good() ? io.Fonts->AddFontFromFileTTF(file, 16) : nullptr;
    };
    if (font("C:/Windows/Fonts/segoeui.ttf") == nullptr) io.Fonts->AddFontDefault();
    s.bold = font("C:/Windows/Fonts/segoeuib.ttf");
    if (s.bold == nullptr) s.bold = io.Fonts->Fonts[0];

    ImPlot::GetStyle().PlotMinSize = { 120, 60 };
    ImGui::StyleColorsDark();
    ImGuiStyle &style = ImGui::GetStyle();
    style.FrameRounding = style.ChildRounding = style.PopupRounding = 4;
    style.FramePadding = { 8, 4 };
    style.WindowPadding = { 8, 6 };
    style.Colors[ImGuiCol_WindowBg] = color(rgb(18, 19, 22));
    style.Colors[ImGuiCol_Border] = color(Line);
    style.Colors[ImGuiCol_Button] = color(rgb(52, 57, 65));
    style.Colors[ImGuiCol_ButtonHovered] = color(rgb(76, 83, 94));
    style.Colors[ImGuiCol_ButtonActive] = color(Accent);
    style.Colors[ImGuiCol_FrameBg] = color(rgb(38, 41, 47));
    style.Colors[ImGuiCol_CheckMark] = color(rgb(255, 90, 80));
    style.Colors[ImGuiCol_SliderGrab] = style.Colors[ImGuiCol_SliderGrabActive] = color(Accent);
    style.Colors[ImGuiCol_Tab] = color(rgb(34, 37, 42));
    style.Colors[ImGuiCol_TabHovered] = style.Colors[ImGuiCol_TabSelected] = color(rgb(150, 32, 36));
    ImPlot::GetStyle().Colors[ImPlotCol_FrameBg] = color(rgb(0, 0, 0, 0));
    ImPlot::GetStyle().Colors[ImPlotCol_PlotBg] = color(rgb(12, 13, 15));

    s.dark = style;
    ImGui::StyleColorsLight();
    style.Colors[ImGuiCol_WindowBg] = color(rgb(196, 198, 206));
    style.Colors[ImGuiCol_ChildBg] = color(rgb(0, 0, 0, 0));
    style.Colors[ImGuiCol_PopupBg] = color(rgb(250, 250, 250));
    style.Colors[ImGuiCol_FrameBg] = color(rgb(255, 255, 255));
    style.Colors[ImGuiCol_Border] = color(rgb(176, 180, 186));
    style.Colors[ImGuiCol_Button] = color(rgb(222, 226, 230));
    style.Colors[ImGuiCol_ButtonHovered] = color(rgb(200, 214, 228));
    style.Colors[ImGuiCol_ButtonActive] = color(rgb(170, 190, 212));
    style.Colors[ImGuiCol_TabSelected] = color(rgb(255, 255, 255));
    style.Colors[ImGuiCol_CheckMark] = color(rgb(200, 26, 32));
    style.Colors[ImGuiCol_TitleBgActive] = color(rgb(240, 240, 240));
    style.FrameBorderSize = 1;
    style.ChildRounding = style.FrameRounding = 0;
    style.ItemSpacing = { 6, 5 };
    style.WindowPadding = { 6, 5 };
    style.FramePadding = { 6, 3 };
    s.light = style;

    ImGui_ImplWin32_Init(s.window);
    ImGui_ImplDX11_Init(s.device, s.context);
    SetWindowLongPtrW(s.window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(&s));
    return true;
}

void TunerWindow::destroy() {
    State &s = *m_state;
    if (s.window == nullptr) return;
    ImGui_ImplDX11_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    s.dropTarget();
    s.chain->Release();
    s.context->Release();
    s.device->Release();
    SetWindowLongPtrW(s.window, GWLP_USERDATA, 0);
    DestroyWindow(s.window);
    s.window = nullptr;
    s.open = false;
}

void TunerWindow::toggle() {
    State &s = *m_state;
    if (!create()) return;
    s.open = !s.open;
    ShowWindow(s.window, s.open ? SW_SHOWNOACTIVATE : SW_HIDE);
}

bool TunerWindow::isOpen() const { return m_state->open; }

bool TunerWindow::hasFocus() const {
    return m_state->open && GetForegroundWindow() == m_state->window;
}

void TunerWindow::showTab(int tab) { m_state->tab = (tab == 1) ? State::TabDyno : (tab == 2) ? State::TabLog : State::TabHome; }
void TunerWindow::showPage(const std::string &name) { m_state->go(name.c_str()); }

void TunerWindow::setSimulator(PistonEngineSimulator *simulator, const std::string &engineName) {
    State &s = *m_state;
    s.simulator = simulator;
    s.engineName = engineName;
    s.undo.clear();
    s.log.clear();
    s.driver = Driver();
    s.launch = s.editing = s.burnout = false;
    s.shownTable = nullptr;
    s.file.clear();
    s.row0 = s.row1 = s.column0 = s.column1 = 0;
    m_session.setSimulator(simulator);
    if (simulator == nullptr) return;
}

TunerWindow::Driver TunerWindow::takeDriver() {
    const Driver driver = m_state->driver;
    m_state->driver.ignition = false;
    m_state->driver.gearChange = 0;
    return driver;
}

void TunerWindow::update(double dt) {
    State &s = *m_state;
    s.sinceFrame += dt;
    if (s.simulator == nullptr) return;
    s.ecu().launchButton = s.open && s.launch;
    s.ecu().burnoutButton = s.open && s.burnout;
    // What the last frame has really simulated
    dt = s.simulator->getCurrentIteration() * s.simulator->getTimestep();
    m_session.update();

    if (!s.open || !s.logging) return;
    const double before = s.time;
    s.time += dt;
    if (std::floor(before * 30) == std::floor(s.time * 30)) return;
    const Ecu::Channels &c = s.ecu().channels();
    const auto f = [](double v) { return static_cast<float>(v); };
    s.log.push_back({ f(s.time), f(c.speed), f(c.throttle), f(c.map), f(c.lambda), f(c.lambdaTarget), f(c.advance),
        f(c.knockRetard), f(c.pulse), f(c.duty) });
    while (s.log.size() > 1800) s.log.pop_front();
}

void TunerWindow::render() {
    State &s = *m_state;
    // 30 pictures per second are enough, the simulation needs the time
    if (!s.open || s.window == nullptr || IsIconic(s.window) || s.sinceFrame < 1 / 31.0) return;
    s.sinceFrame = 0;
    if (s.resized && s.width > 0 && s.height > 0) {
        s.dropTarget();
        s.chain->ResizeBuffers(0, s.width, s.height, DXGI_FORMAT_UNKNOWN, 0);
        s.createTarget();
        s.resized = false;
    }
    if (s.target == nullptr) return;

    ImGui_ImplDX11_NewFrame();
    ImGui_ImplWin32_NewFrame();
    ImGui::NewFrame();
    s.drawAll();
    ImGui::Render();
    const float clear[4] = { 0.07f, 0.075f, 0.085f, 1 };
    s.context->OMSetRenderTargets(1, &s.target, nullptr);
    s.context->ClearRenderTargetView(s.target, clear);
    ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
    s.chain->Present(0, 0);
}

bool TunerWindow::saveScreenshot(const std::string &filename) {
    State &s = *m_state;
    if (s.window == nullptr || s.target == nullptr) return false;
    ID3D11Resource *source = nullptr;
    s.target->GetResource(&source);
    D3D11_TEXTURE2D_DESC d = {};
    static_cast<ID3D11Texture2D *>(source)->GetDesc(&d);
    d.Usage = D3D11_USAGE_STAGING;
    d.BindFlags = d.MiscFlags = 0;
    d.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    ID3D11Texture2D *copy = nullptr;
    bool good = false;
    // Presenting may have thrown the picture away: draw it again
    s.context->OMSetRenderTargets(1, &s.target, nullptr);
    if (ImGui::GetDrawData() != nullptr) ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
    if (SUCCEEDED(s.device->CreateTexture2D(&d, nullptr, &copy))) {
        s.context->CopyResource(copy, source);
        D3D11_MAPPED_SUBRESOURCE map;
        if (SUCCEEDED(s.context->Map(copy, 0, D3D11_MAP_READ, 0, &map))) {
            BITMAPFILEHEADER file = {};
            BITMAPINFOHEADER info = {};
            file.bfType = 0x4D42;
            file.bfOffBits = sizeof(file) + sizeof(info);
            file.bfSize = file.bfOffBits + 4 * d.Width * d.Height;
            info.biSize = sizeof(info);
            info.biWidth = d.Width;
            info.biHeight = -static_cast<LONG>(d.Height);
            info.biPlanes = 1;
            info.biBitCount = 32;
            std::ofstream out(filename, std::ios::binary);
            out.write(reinterpret_cast<const char *>(&file), sizeof(file));
            out.write(reinterpret_cast<const char *>(&info), sizeof(info));
            std::vector<unsigned char> line(4 * d.Width);
            for (UINT y = 0; y < d.Height; ++y) {
                const unsigned char *from = static_cast<const unsigned char *>(map.pData) + y * map.RowPitch;
                for (UINT x = 0; x < d.Width; ++x) {
                    line[4 * x] = from[4 * x + 2];
                    line[4 * x + 1] = from[4 * x + 1];
                    line[4 * x + 2] = from[4 * x];
                    line[4 * x + 3] = 255;
                }
                out.write(reinterpret_cast<const char *>(line.data()), line.size());
            }
            out.close();
            good = !out.fail();
            s.context->Unmap(copy, 0);
        }
        copy->Release();
    }
    source->Release();
    return good;
}
