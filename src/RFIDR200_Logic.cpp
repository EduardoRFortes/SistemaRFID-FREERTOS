#include "RFIDR200.h"

const char *getCommandName(R200_Command cmd);
// Constructor para HardwareSerial
// O '&' depois de HardwareSerial significa que estamos passando uma referência ao objeto.
RFIDR200::RFIDR200(HardwareSerial &serial, uint32_t baudRate) : serial(serial), baudRate(baudRate) {}
void printHexArray(const char *prefix, const uint8_t *data, size_t length);
// O construtor de SoftwareSerial foi removido.

void RFIDR200::begin()
{
    // A chamada para serial.begin() foi REMOVIDA daqui.
    // Isso é MUITO IMPORTANTE. A inicialização da porta serial, especialmente
    // a definição dos pinos RX/TX no ESP32, DEVE ser feita no arquivo principal (main.cpp).
    // Esta função pode ser usada no futuro para outros comandos de inicialização do módulo.
}

// Função para definir os parâmetros avançados do protocolo Gen2 (Query e Session)
// startQ: Valor Q inicial (0-15)
// minQ: Valor Q mínimo para o algoritmo dinâmico (0-15)
// maxQ: Valor Q máximo para o algoritmo dinâmico (0-15)
// session: A sessão de inventário (S0, S1, S2, S3)
bool RFIDR200::setQueryParameters(uint8_t startQ, uint8_t minQ, uint8_t maxQ, uint8_t session)
{

    uint8_t command[] = {
        0xAA, 0x00, 0x0E, 0x00, 0x02, // Cabeçalho, Código do Comando, Tamanho do payload
        0x00,                         // Byte para os parâmetros 1 (conterá startQ e session)
        0x00,                         // Byte para os parâmetros 2 (conterá minQ e maxQ)
        0x00,                         // Espaço para o checksum
        0xDD                          // Fim do comando
    };

    // Esta parte "empacota" os seus parâmetros em 2 bytes, usando operações de bits.
    // Byte de Parâmetro 1: startQ nos 4 bits de cima, Session nos 2 bits de baixo.
    command[5] = (startQ << 4) | (session & 0x03);
    // Byte de Parâmetro 2: maxQ nos 4 bits de cima, minQ nos 4 bits de baixo.
    command[6] = (maxQ << 4) | (minQ & 0x0F);

    // Calcula o checksum e insere no pacote
    command[7] = calculateChecksum(command, 8);

    // Limpa o buffer e envia o comando
    while (serial.available())
        serial.read();
    sendCommand(command, sizeof(command));

    // Espera e verifica a resposta de sucesso
    uint8_t responseBuffer[256];
    if (getResponse(responseBuffer, sizeof(responseBuffer)))
    {
        // Verifica se a resposta corresponde ao comando enviado e se o status é sucesso (0x00)
        if (responseBuffer[2] == 0x0E && responseBuffer[5] == 0x00)
        {
            return true; // Sucesso!
        }
    }

    // Se não houver resposta ou se a resposta indicar erro, retorna falso.
    return false;
}

bool RFIDR200::setTransmitPower(uint16_t power)
{
    uint8_t command[] = {
        0xAA, 0x00, 0xB6, 0x00, 0x02, (uint8_t)(power >> 8), (uint8_t)(power & 0xFF), 0x00, 0xDD};
    command[7] = calculateChecksum(command, 8);

    // Limpa o buffer de receção antes de enviar para garantir que lemos a resposta correta.
    while (serial.available())
        serial.read();

    sendCommand(command, sizeof(command));

    // Espera por uma resposta do módulo.
    uint8_t responseBuffer[10];
    if (getResponse(responseBuffer, sizeof(responseBuffer)))
    {
        // Verifica se a resposta corresponde ao comando enviado (0xB6) e se o status é sucesso (0x00).
        if (responseBuffer[2] == 0xB6 && responseBuffer[5] == 0x00)
        {
            return true; // Sucesso!
        }
    }

    // Se não houver resposta (timeout) ou a resposta indicar um erro, retorna falso.
    return false;
}

void RFIDR200::initiateMultiplePolling(uint16_t count)
{
    uint8_t command[] = {0xAA, 0x00, 0x27, 0x00, 0x03, 0x22, (uint8_t)(count >> 8), (uint8_t)(count & 0xFF), 0x00, 0xDD};
    command[8] = calculateChecksum(command, 9); // Checksum é calculado sobre 9 bytes
    sendCommand(command, sizeof(command));
}

// Dentro de RFIDR200.cpp:
// ... (outras funções)

// Função que espera a resposta do módulo (É A FUNÇÃO MAIS CRÍTICA!)
// bool RFIDR200::getResponse(uint8_t *buffer, size_t length, uint32_t timeout)
// {
//     uint32_t startTime = millis();
//     size_t bufferIndex = 0;
//     int frameLength = -1;

//     // O loop espera pelo frame completo
//     while ((millis() - startTime) < timeout)
//     {
//         if (serial.available())
//         {
//             uint8_t byteRead = serial.read();

//             if (bufferIndex == 0 && byteRead != 0xAA)
//             {
//                 // Espera pelo Header (0xAA)
//                 continue;
//             }

//             if (bufferIndex < length)
//             {
//                 buffer[bufferIndex++] = byteRead;
//             }
//             else
//             {
//                 // Buffer cheio, descarta o byte
//                 continue;
//             }

//             if (bufferIndex >= 5 && frameLength == -1)
//             {
//                 // Calcula o tamanho total do frame
//                 int payloadLength = (buffer[3] << 8) | buffer[4];
//                 frameLength = 5 + payloadLength + 2; // Cabeçalho + Payload + Checksum + Fim (DD)
//             }

//             if (frameLength != -1 && bufferIndex >= (size_t)frameLength)
//             {
//                 return true; // Frame completo recebido
//             }
//         }

//         // CORREÇÃO CRÍTICA: Cede o controle ao FreeRTOS para evitar o Watchdog.
//         // Se a CPU esperar muito tempo aqui, ela reinicia.
//         vTaskDelay(pdMS_TO_TICKS(10));
//     }
//     return false; // Timeout
// }

bool RFIDR200::getResponse(uint8_t *buffer,
                           size_t length,
                           uint32_t timeout)
{
    if (buffer == nullptr || length < 7)
    {
        return false;
    }

    uint32_t startTime = millis();
    size_t bufferIndex = 0;
    size_t frameLength = 0;

    while ((uint32_t)(millis() - startTime) < timeout)
    {
        if (serial.available() > 0)
        {
            int received = serial.read();

            if (received < 0)
            {
                continue;
            }

            uint8_t byteRead = static_cast<uint8_t>(received);

            // Aguarda o Header AA
            if (bufferIndex == 0 && byteRead != 0xAA)
            {
                continue;
            }

            // Impede escrita fora dos limites
            if (bufferIndex >= length)
            {
                Serial.println("Escrita fora do limite");
                return false;
            }

            buffer[bufferIndex++] = byteRead;

            // Após receber Header, Type, Command e PL
            if (bufferIndex == 5)
            {
                size_t payloadLength =
                    (static_cast<size_t>(buffer[3]) << 8) |
                    static_cast<size_t>(buffer[4]);

                frameLength = 5 + payloadLength + 2;

                // O frame não cabe no buffer
                if (frameLength > length)
                {
                    Serial.println("O frame não cabe no buffer");
                    return false;
                }
            }

            // Verifica o frame completo
            if (frameLength > 0 &&
                bufferIndex == frameLength)
            {
                // O último byte deve ser DD
                if (buffer[frameLength - 1] != 0xDD)
                {
                    return false;
                }

                // Soma Type até o último byte de dados
                uint8_t checksum = 0;
                size_t checksumIndex = frameLength - 2;

                for (size_t i = 1; i < checksumIndex; i++)
                {
                    checksum += buffer[i];
                }

                // Valida checksum
                if (checksum != buffer[checksumIndex])
                {
                    return false;
                }

                return true;
            }
        }

        // Cede tempo ao FreeRTOS
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    return false; // Timeout
}

// ... (o resto do seu RFIDR200.cpp)

// --- O RESTANTE DO SEU CÓDIGO .CPP PERMANECE O MESMO ---
// (As funções abaixo não precisam de alteração)

void RFIDR200::readTagData(uint32_t accessPassword, uint8_t memBank, uint16_t address, uint16_t length, uint8_t *data)
{
    uint8_t command[] = {
        0xAA, 0x00, 0x39, 0x00, 0x09,
        (uint8_t)(accessPassword >> 24), (uint8_t)(accessPassword >> 16),
        (uint8_t)(accessPassword >> 8), (uint8_t)(accessPassword & 0xFF),
        memBank,
        (uint8_t)(address >> 8), (uint8_t)(address & 0xFF),
        (uint8_t)(length >> 8), (uint8_t)(length & 0xFF),
        0x00, 0xDD};
    command[14] = calculateChecksum(command, 15);
    sendCommand(command, sizeof(command));
    getResponse(data, length * 2 + 10);
}

void RFIDR200::writeTagData(uint32_t accessPassword, uint8_t memBank, uint16_t address, uint16_t length, uint8_t *data)
{
    uint8_t command[16 + (length * 2)] = {
        0xAA, 0x00, 0x49, 0x00, static_cast<uint8_t>(9 + length * 2),
        (uint8_t)(accessPassword >> 24), (uint8_t)(accessPassword >> 16),
        (uint8_t)(accessPassword >> 8), (uint8_t)(accessPassword & 0xFF),
        memBank,
        (uint8_t)(address >> 8), (uint8_t)(address & 0xFF),
        (uint8_t)(length >> 8), (uint8_t)(length & 0xFF)};
    for (uint16_t i = 0; i < length * 2; i++)
    {
        command[14 + i] = data[i];
    }
    command[14 + length * 2] = calculateChecksum(command, 15 + length * 2);
    command[15 + length * 2] = 0xDD;
    printHexArray("Gravando: ", command, sizeof(command));
    sendCommand(command, sizeof(command));
}

// Função para configurar os parâmetros do recetor (sensibilidade vs. velocidade)
bool RFIDR200::setDemodulatorParameters(uint8_t mixerGain, uint8_t ifGain, uint16_t threshold)
{
    uint8_t command[] = {
        0xAA, 0x00, 0xF0, 0x00, 0x04, // Cabeçalho, Comando, Tamanho do Payload
        mixerGain,                    // Parâmetro 1: Mixer Gain
        ifGain,                       // Parâmetro 2: IF Gain
        (uint8_t)(threshold >> 8),    // Parâmetro 3 (parte alta): Threshold MSB
        (uint8_t)(threshold & 0xFF),  // Parâmetro 3 (parte baixa): Threshold LSB
        0x00,                         // Espaço para o checksum
        0xDD                          // Fim
    };

    // O checksum agora é na posição 9
    command[9] = calculateChecksum(command, 10);

    while (serial.available())
        serial.read();
    sendCommand(command, sizeof(command));

    Serial.print("Threshodls: ");
    for (size_t i = 0; i < sizeof(command); i++)
    {
        if (command[i] < 0x10)
            Serial.print('0');
        Serial.print(command[i], HEX);
        Serial.print(' ');
    }

    Serial.println('dsfsdf');

    uint8_t responseBuffer[10];
    if (getResponse(responseBuffer, sizeof(responseBuffer)))
    {
        // A resposta de sucesso para o comando 0xF0 é (FrameType 0x01, Comando 0xF0, Status 0x00)
        // Na nossa biblioteca, isto corresponde a verificar o comando (posição 2) e o status (posição 5)
        if (responseBuffer[2] == 0xF0 && responseBuffer[5] == 0x00)
        {
            Serial.print("Threshodls R: ");
            for (size_t i = 0; i < sizeof(responseBuffer); i++)
            {
                if (command[i] < 0x10)
                    Serial.print('0');
                Serial.print(responseBuffer[i], HEX);
                Serial.print(' ');
            }

            Serial.println();

            return true; // Sucesso!
        }
    }

    return false; // Falha
}

void RFIDR200::initiateSinglePolling()
{
    uint8_t command[] = {0xAA, 0x00, 0x22, 0x00, 0x00, 0x22, 0xDD};
    sendCommand(command, sizeof(command));
}

void RFIDR200::stopMultiplePolling()
{
    uint8_t command[] = {0xAA, 0x00, 0x28, 0x00, 0x00, 0x28, 0xDD};
    sendCommand(command, sizeof(command));
    uint8_t buffer[256];
    if (getResponse(buffer, size_t(command)))
    {
        Serial.println("Fim StopMultiPolling ");
    }
}

void RFIDR200::parseTagResponse(uint8_t *response, uint8_t &rssi, uint8_t (&epc)[12])
{
    rssi = response[5];
    memcpy(epc, &response[8], 12);
}

void RFIDR200::sendCommand(uint8_t *command, size_t length)
{
    while (serial.available() > 0)
    {
        serial.read();
    }
    serial.write(command, length);
}

void RFIDR200::sendC(uint8_t *command, size_t length)
{
    while (serial.available() > 0)
    {
        serial.read();
    }
    serial.write(command, length);
}

void RFIDR200::getWorkArea()
{
    uint8_t command[] = {0xAA, 0x00, 0x08, 0x00, 0x00, 0x08, 0xDD};
    sendCommand(command, sizeof(command));
    uint8_t buffer[8];

    if (getResponse(buffer, sizeof(buffer)))
    {
        for (int i = 0; i < 8; i++)
        {
            if (buffer[i] < 0x10)
            {
                Serial.print("0");
            }

            Serial.print(buffer[i], HEX);
            Serial.print(" ");
        }
    }

    Serial.println("Fim Resposta");
}

void RFIDR200::getModuleInformation()
{
    uint8_t command[] = {0xAA, 0x00, 0x03, 0x00, 0x01, 0x00, 0x04, 0xDD};
    sendCommand(command, sizeof(command));
    uint8_t buffer[10];
    if (getResponse(buffer, 8))
    {

        Serial.print("Resposta R200: ");

        for (int i = 0; i < 10; i++)
        {
            if (buffer[i] < 0x10)
                Serial.print('0');
            Serial.print(buffer[i], HEX);
            Serial.print(' ');
        }

        Serial.println();
        Serial.print("Comando enviado: ");

        for (size_t i = 0; i < sizeof(command); i++)
        {
            if (command[i] < 0x10)
                Serial.print('0');
            Serial.print(command[i], HEX);
            Serial.print(' ');
        }

        Serial.println();
    }
};

void RFIDR200::setParameters()
{
    // uint8_t command[] = {
    //     0xAA, 0x00, 0x0C, 0x00, 0x13,                                           // Header(0xAA), Type(0x00), Command(0x0C), PL(0x0013)
    //     0x01,                                                                   // SelParam (MemBank EPC)[cite: 1]
    //     0x00, 0x00, 0x00, 0x20,                                                 // Ptr (Inicia no bit 32)[cite: 1]
    //     0x60,                                                                   // MaskLen (96 bits = 12 bytes da tag)[cite: 1]
    //     0x00,                                                                   // Truncate (Desabilitado)[cite: 1]
    //     0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, // Mask (Sua Tag exata)
    //     0x00,                                                                   // Checksum (Calculado: 0xA0 + 0x5B1 = 0x651 -> LSB: 0x51)[cite: 1]
    //     0xDD                                                                    // End(0xDD)[cite: 1]
    // };

    uint8_t command[] = {

        0xAA, 0x00, 0x0C, 0x00, 0x13,
        0x01, 0x00, 0x00, 0x00, 0x20, 0x60, 0x00,
        0xE2, 0x80, 0x11, 0x91, 0xA5, 0x03, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42,
        0xD8, 0xDD};

    // command[24] = calculateChecksum(command, sizeof(command));
    printHexArray("TAG C: ", command, sizeof(command));
    sendCommand(command, sizeof(command));
    delay(1000);
    uint8_t buffer[10];
    // getResponse(buffer, sizeof(buffer));

    printHexArray("Resp: ", buffer, sizeof(command));
    delay(1000);
    // readTagUserMemory();
    delay(1000);
    uint8_t epcOriginal[] = {0xE2, 0x80, 0x11, 0x91, 0xA5, 0x03, 0x00, 0x65, 0x3C, 0xF1, 0xCA, 0xA9};
}

void RFIDR200::getModuleConfig(R200_Command cmd)
{
    uint8_t command[] = {
        R200_FrameHeader,
        FrameType_Command,
        cmd,
        0x00,
        0x00,
        0x00,
        R200_FrameEnd};
    uint8_t buffer[32];

    command[5] = calculateChecksum(command, sizeof(command));

    sendCommand(command, sizeof(command));

    if (getResponse(buffer, sizeof(buffer)))
    {
        size_t payloadLen = (static_cast<size_t>(buffer[3]) << 8) | buffer[4];
        printHexArray(getCommandName(cmd), buffer, 5 + payloadLen + 2);
    }
}

bool RFIDR200::
    readTagUserMemory()
{
    // Definição do frame baseando-se nos parâmetros do comando 0x39 (Read label data storage area)[cite: 1]
    // Access Password: 0x0000FFFF | MemBank: 0x03 (User area)[cite: 1]
    // SA (Offset): 0x0000 | DL (Length): 0x0002 Words | Checksum: 0x45[cite: 1]
    uint8_t command[] = {
        0xAA, 0x00, 0x39, 0x00, 0x09, // Header, Type, Command, PL(MSB), PL(LSB)
        0x00, 0x00, 0x00, 0x00,       // Access Password
        0x02,                         // MemBank: User area
        0x00, 0x00,                   // SA: Endereço inicial (0x0000)
        0x00, 0x04,                   // DL: Quantidade a ser lida (2 Words = 4 Bytes)
        0x00,                         // Checksum
        0xDD                          // End
    };

    command[14] = calculateChecksum(command, sizeof(command));

    // Limpa a UART e envia o pacote via rotina nativa[cite: 2, 5]
    sendCommand(command, sizeof(command));

    uint8_t responseBuffer[64];

    // Aguarda o fechamento do frame com o byte 0xDD (timeout de 500ms)[cite: 5]
    if (getResponse(responseBuffer, sizeof(responseBuffer), 500))
    {
        printHexArray("Response g: ", responseBuffer, sizeof(responseBuffer));

        // Verifica se o módulo rejeitou o comando com um frame de erro (0xFF)[cite: 2]
        if (responseBuffer[2] == 0xFF)
        {
            Serial.printf("Erro de leitura na tag. Codigo R200: %02X\n", responseBuffer[5]);
            return false;
        }

        // Valida se a resposta corresponde ao comando de leitura 0x39
        if (responseBuffer[2] == 0x39)
        {

            // Extrai o tamanho real do payload da resposta[cite: 5]
            size_t payloadLength = (static_cast<size_t>(responseBuffer[3]) << 8) |
                                   static_cast<size_t>(responseBuffer[4]);

            Serial.print("Dados lidos do banco USER: ");

            // O payload da resposta do R200 inicia no índice 5.
            // Os dados da memória da tag são impressos em formato Hexadecimal.
            for (size_t i = 0; i < payloadLength; i++)
            {
                Serial.printf("%02X ", responseBuffer[5 + i]);
            }

            Serial.println();
            return true;
        }
    }

    Serial.println("Timeout: Sem resposta ao comando 0x39.");
    return false;
}
void RFIDR200::processMqttCommand(PubSubClient &mqttClient,
                                  const char *responseTopic,
                                  uint8_t *command,
                                  size_t length)
{
    // 1. Limpa a UART e envia o comando usando sua função nativa
    sendCommand(command, length);

    // 2. Buffer para receber a resposta
    uint8_t responseBuffer[256];
    uint32_t timeout_ms = 500;

    // 3. Aguarda e valida a resposta do R200
    if (getResponse(responseBuffer, sizeof(responseBuffer), timeout_ms))
    {
        // Calcula o tamanho exato do frame: Header + Type + Command + PL(2) + Parameter + Checksum + End
        size_t payloadLength = (static_cast<size_t>(responseBuffer[3]) << 8) |
                               static_cast<size_t>(responseBuffer[4]);

        size_t frameLength = 5 + payloadLength + 2;

        // 4. Publica o frame binário de volta usando a biblioteca PubSubClient
        mqttClient.publish(responseTopic, responseBuffer, frameLength);
    }
    else
    {
        // Envia mensagem de erro em JSON caso o frame falhe ou o módulo não responda
        const char *errorMsg = "{\"error\": \"r200_timeout_or_invalid\"}";
        mqttClient.publish(responseTopic, (const uint8_t *)errorMsg, strlen(errorMsg));
    }
}

uint8_t RFIDR200::calculateChecksum(uint8_t *command, size_t length)
{
    uint8_t checksum = 0;
    for (size_t i = 1; i < length - 1; i++)
    { // Checksum calculation usually excludes start and end bytes
        checksum += command[i];
    }
    return checksum & 0xFF;
}

bool RFIDR200::hasValidTag(uint8_t *response)
{

    if (response[2] == 0xFF)
    {
        checkErrorCode(response[5]);
        return false;
    }

    if (response[1] == 0x02 && response[2] == 0x22)
    {
        return true;
    }

    return false;
}

int RFIDR200::checkErrorCode(uint8_t code)
{
    switch (code)
    {
    case 0x17:
        Serial.println("Error: Command code error.");
        return 2;
    case 0x20:
        Serial.println("Error: FHSS Fail.");
        return 2;
    case 0x15: /*Serial.println("Info: Inventory Fail (No tag found).");*/
        return 1;
    case 0x16:
        Serial.println("Error: Access Fail.");
        return 2;
    case 0x09:
        Serial.println("Error: Read Fail.");
        return 2;
    case 0xA0:
        Serial.println("Error: Read Error.");
        return 2;
    case 0x10:
        Serial.println("Error: Write Fail.");
        return 2;
    case 0xB0:
        Serial.println("Error: Write Error.");
        return 2;
    case 0x13:
        Serial.println("Error: Lock Fail.");
        return 2;
    case 0xC0:
        Serial.println("Error: Lock Error.");
        return 2;
    case 0x12:
        Serial.println("Error: Kill Fail.");
        return 2;
    default:
        Serial.print("Error: Unknown Code: 0x");
        Serial.println(code, HEX);
        return 2;
    }
    return 0;
}
// ... (O resto das suas funções como killTag, lockTag, etc. podem ficar aqui sem alterações)

void printHexArray(const char *prefix, const uint8_t *data, size_t length)
{
    Serial.print(prefix);
    Serial.print(": ");
    for (size_t i = 0; i < length; i++)
    {
        if (data[i] < 0x10)
        {
            Serial.print('0');
        }
        Serial.print(data[i], HEX);
        Serial.print(' ');
        if (data[i] == 0xDD)
        {
            Serial.print("FIM");
        }
    }
    Serial.println(); // Quebra de linha ao final
}

const char *getCommandName(R200_Command cmd)
{
    switch (cmd)
    {
    case CMD_GetModuleInfo:
        return "CMD_GetModuleInfo";
    case CMD_GetWorkingChannel:
        return "Get Working Channel";
    case CMD_GetWorkArea:
        return "Get Work Area";
    default:
        return "CMD_Desconhecido";
    }
}