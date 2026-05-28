package main

import (
    "encoding/json"
    "flag"
    "fmt"
    "os"
    "os/signal"
    "golang.org/x/sys/unix"
    "time"
    "github.com/goburrow/modbus"
    "encoding/binary"
    "syscall"
    "unsafe"
    "hash/crc32"
    "math"
)

const (
    version = "0.35" 
    
    //0.23 Cambia punto de toma de timestap despues de recibir datos
    //0.26 Nueva funcion para calculo simultaneo PotenciaMediaImportada y PotenciaMediaExportada teniendo en cuenta si potencia positiva o negativa 
    //0.27 Eliminacion de la vieja estructura de datos para tiempo Unix 32bits
    //0.28 Inclusión de parametro -m numero de muestras-segundo para potencia media (default 900) y cambio de -w por -i (intervalo de muestreo, default 2).
    //0.30 Solución al error de "energía atrapada" manteniendo el sistema incremental de área mediante timeDiff real.
    //0.31 Elimina el flag -t. El modo temporizado es implícito si se usa -i. Aclara el help de -m.
    //0.32 Gestión de cierre limpio de puerto serie y reintento robusto tras errores de recepción.
    //0.33 Implementación de flush directo de puerto serie (TCFLSH) para evitar bloqueos del bus.
    //0.34 Cálculo interno de potencias medias en milivatios (aritmética entera) para evitar derivas.
    //0.35 Optimización de cálculo de media mediante acumuladores (suma entrante / resta saliente).

    date = "14-01-2025"

    author = "Junav"
)
const (
    shmKey1   = 0x00001264 // Clave para área de memoria compartida con unix time de 64bits
    IPC_CREAT = 01000      // Crear el segmento si no existe
)


// Estructura de 64 bytes para los datos electricos 
type Data struct {
    Timestamp                       int64   `json:"timestamp"`
    ActivePower                     float32 `json:"active_power"`
    ReactivePower                   float32 `json:"reactive_power"`
    Voltage                         float32 `json:"voltage"`
    Current                         float32 `json:"current"`
    Frequency                       float32 `json:"frequency"`
    PowerFactor                     float32 `json:"power_factor"`
    ImportActiveEnergy              float32 `json:"import_active_energy"`
    ExportActiveEnergy              float32 `json:"export_active_energy"`
    ImportReactiveEnergy            float32 `json:"import_reactive_energy"`
    ExportReactiveEnergy            float32 `json:"export_reactive_energy"`
    PotenciaMediaImportada          float32 `json:"potencia_media_importada"`
    PotenciaMediaExportada          float32 `json:"potencia_media_exportada"`
    Ventana                         int32   `json:"ventana"`
    Crc32                         	uint32  `json:"crc32"`    // reservado para CRC32. Casos especiales 0 -> No usado; -1 -> Error general
}
const sizeOfData = int(unsafe.Sizeof(Data{}))
// Funcion y variables globales que devuelve la potencia media importada, la potencia media exportada y la ventana de integración
var numSamples      int32           // Numero de muestras a un segundo por muestras
var samplesImp[]    int32           // Almacena milivatios (W * 1000)
var samplesExp[]    int32           // Almacena milivatios (W * 1000)
var ventana         int32 = 1       // Ventana empieza con valor 1 y se va incrementando
var lastUnixTime    int64 = -1      // Rastro del tiempo para evitar energía atrapada
var accumImp        int64 = 0       // Acumulador persistente para evitar sumatorio total
var accumExp        int64 = 0       // Acumulador persistente para evitar sumatorio total
const scale         = 1000          // Factor de escala para trabajar en enteros (mW)

func potencia_media(unixTime int64, value float32) (float32, float32, int32){
    var valImpMW    int32
    var valExpMW    int32

    // Convertimos la entrada a milivatios (entero)
    valTotalMW := int32(math.Round(float64(value * scale)))

    if valTotalMW >= 0 {
        valImpMW = valTotalMW
        valExpMW = 0
    } else{
        valImpMW = 0
        valExpMW = -valTotalMW
    }

	if lastUnixTime == -1 {
		lastUnixTime = unixTime
		idx := int32(unixTime % int64(numSamples))
		samplesImp[idx] = valImpMW
		samplesExp[idx] = valExpMW
		accumImp = int64(valImpMW)
		accumExp = int64(valExpMW)
		ventana = 1
		return float32(valImpMW) / scale, float32(valExpMW) / scale, 1
	}

	timeDiff := unixTime - lastUnixTime

	// Caso 1: Salto de tiempo mayor o igual a la ventana completa (limpieza total)
	if timeDiff >= int64(numSamples) {
		for i := int32(0); i < numSamples; i++ {
			samplesImp[i] = 0
			samplesExp[i] = 0
		}
		accumImp = 0
		accumExp = 0
		ventana = 1
	} else if timeDiff > 0 {
		// Caso 2: Salto normal. Iteramos usando el tiempo real transcurrido
		prevIdx := int32(lastUnixTime % int64(numSamples))
		startValImp := int64(samplesImp[prevIdx])
		startValExp := int64(samplesExp[prevIdx])

		for i := int64(1); i <= timeDiff; i++ {
			currIdx := int32((lastUnixTime + i) % int64(numSamples))
			
			// Restamos del acumulador el valor antiguo que va a salir del buffer
			accumImp -= int64(samplesImp[currIdx])
			accumExp -= int64(samplesExp[currIdx])

			// Interpolar valores en milivatios (aritmética de 64 bits para evitar desbordamiento intermedio)
			samplesImp[currIdx] = int32(startValImp + (i * (int64(valImpMW) - startValImp)) / timeDiff)
			samplesExp[currIdx] = int32(startValExp + (i * (int64(valExpMW) - startValExp)) / timeDiff)

			// Sumamos al acumulador el nuevo valor (real o interpolado)
			accumImp += int64(samplesImp[currIdx])
			accumExp += int64(samplesExp[currIdx])

			if ventana < numSamples {
				ventana++
			}
		}
	} else {
		// Caso 3: Mismo segundo Unix (actualización del valor actual)
		idx := int32(unixTime % int64(numSamples))
		accumImp -= int64(samplesImp[idx])
		accumExp -= int64(samplesExp[idx])

		samplesImp[idx] = valImpMW
		samplesExp[idx] = valExpMW

		accumImp += int64(samplesImp[idx])
		accumExp += int64(samplesExp[idx])
	}

	lastUnixTime = unixTime

	return float32(accumImp) / (float32(ventana) * scale), float32(accumExp) / (float32(ventana) * scale), ventana
}

// Función para calcular el CRC32 
func calculateCRC32(data *Data) uint32 { 
    // Calcular el tamaño total de la estructura y restar el tamaño del campo Crc32 
    size := unsafe.Sizeof(*data) - unsafe.Sizeof(data.Crc32) 
    // Crear un slice de bytes que cubra los primeros bytes antes del campo Crc32 
    byteSlice := (*[sizeOfData]byte)(unsafe.Pointer(data))[:size:size] 
    // Calcular el CRC32 del slice de bytes utilizando crc32.ChecksumIEEE 
    crc32Value := crc32.ChecksumIEEE(byteSlice) 
    return crc32Value 
}

func main() {
    // Definir los parámetros de línea de comando -d, -w, -t, -v, -s, -json y -help
    device := flag.String("d", "/dev/ttyUSB0", "serial device")
    waitInterval := flag.Int("i", 0, "Intervalo de consulta a medidor en segundos (0 para una sola lectura)")
    baudRate := flag.Int("v", 2400, "Velocidad en baudios para comunicación serie con medidor")
    slaveId := flag.Int("s", 1, "Dirección del dispositivo esclavo")
    nmuestras := flag.Int("m", 900, "Número de segundos de la ventana para las potencias medias (900 por defecto)")
    jsonOutput := flag.Bool("json", false, "Salida standar output en formato JSON")
    help := flag.Bool("h", false, "Muestra información de ayuda")
    flag.Parse()

    // Mostrar información de ayuda si se especifica el parámetro -help
    if *help {
        fmt.Fprintln(os.Stdout, "Eastron Modbus RTU Reader (SDM 120, SDM 220, SDM 230)")
        fmt.Fprintf(os.Stdout, "Version: %s\n", version)
        fmt.Fprintf(os.Stdout, "Date: %s\n", date)
        fmt.Fprintf(os.Stdout, "Author: %s\n\n", author)
        fmt.Fprintln(os.Stdout, "Usage:")
        flag.PrintDefaults()
        return
    }

    // Calcular los tamaños de segmentos de memoria compartida basado en la estructura Data
    shmSize1 := int(unsafe.Sizeof(Data{}))
    
    // Crear o abrir el segmento de SHM la claves shmKey1 con permisos lectura/escritura para todos 666
    shmid1, _, errno := syscall.Syscall(syscall.SYS_SHMGET, uintptr(shmKey1), uintptr(shmSize1), IPC_CREAT|0666)
    if errno != 0 {
        fmt.Fprintln(os.Stderr, "Error creando el segmento de memoria compartida:", errno)
        return
    }

    // Mapear el segmentos de memoria compartida
    mem1, _, errno := syscall.Syscall(syscall.SYS_SHMAT, shmid1, 0, 0)
    if errno != 0 {
        fmt.Fprintln(os.Stderr, "Error mapeando el segmento de memoria compartida:", errno)
        return
    }
    // Crear instancia de la estructura Data y escribir directamente en la memoria compartida
    data := (*Data)(unsafe.Pointer(mem1))
    
    // Obtiene espacio para SamplesImp y SamplesExp para calculo de potencias medias
    numSamples = int32(*nmuestras)
    samplesImp  = make([]int32, numSamples)
    samplesExp  = make([]int32, numSamples)

	ficheroAbierto := false 

    var handler *modbus.RTUClientHandler
    var client modbus.Client

    // flushSerialPort: Vacía los buffers de entrada/salida del puerto serie usando TCFLSH
    flushSerialPort := func(dev string) {
        // Abrimos el puerto directamente para obtener el File Descriptor
        f, err := os.OpenFile(dev, syscall.O_RDWR|syscall.O_NOCTTY|syscall.O_NONBLOCK, 0666)
        if err != nil {
            return
        }
        defer f.Close()

        // Llamada ioctl para vaciar buffers de entrada y salida
        syscall.Syscall(unix.SYS_IOCTL, f.Fd(), unix.TCFLSH, unix.TCIOFLUSH)
        // Limpieza de buffers a nivel de kernel para asegurar sincronización Modbus
        _ = unix.IoctlSetInt(int(f.Fd()), unix.TCFLSH, unix.TCIOFLUSH)
        time.Sleep(100 * time.Millisecond) // Pequeña pausa para que el hardware procese
    }

    // Manejador para salida limpia (liberar puerto serie)
    c := make(chan os.Signal, 1)
    signal.Notify(c, os.Interrupt, syscall.SIGTERM)
    go func() {
        <-c
        if ficheroAbierto && handler != nil {
            handler.Close()
        }
        os.Exit(0)
    }()

    // Función para realizar la lectura y mostrar los resultados
    readAndPrint := func() {

        if !ficheroAbierto {
            flushSerialPort(*device)

            time.Sleep(200 * time.Millisecond) // Pequeña pausa para estabilizar bus
            handler = modbus.NewRTUClientHandler(*device)
            handler.BaudRate = *baudRate
            handler.Parity = "N"
            handler.DataBits = 8
            handler.StopBits = 1
            handler.SlaveId = byte(*slaveId)
            handler.Timeout = 1 * time.Second

            // Conectar al dispositivo Modbus
            err := handler.Connect()
            if err != nil {
                fmt.Fprintln(os.Stderr, "Error al conectar:", err)
                return
            }

            // Crear un cliente Modbus
            client = modbus.NewClient(handler)
            ficheroAbierto=true
        }
        // Posicion original de Obtener la marca de tiempo UNIX
        // unixTime := time.Now().Unix()

        // Leer 100 registros (200 bytes) de una sola vez
        results, err := client.ReadInputRegisters(0, 100)
        if err != nil {
            fmt.Fprintln(os.Stderr, "Error al leer los registros:", err)
            handler.Close()
            ficheroAbierto=false
            data.Crc32=uint32(0xFFFFFFFF)
            return

        }

        // Punto cambiado para Obtener la marca de tiempo UNIX despues de recibir los datos
        unixTime := time.Now().Unix()
        
        // Verificar que leímos la cantidad correcta de bytes
        if len(results) != 200 {
            fmt.Fprintf(os.Stderr, "Número incorrecto de bytes leídos: %d\n", len(results))
            handler.Close()
            ficheroAbierto=false
            data.Crc32=uint32(0xFFFFFFFF)
            return
        }

        // Función para convertir bytes a float32
        // Optimizado para ARMv6: evita asignaciones de memoria y usa conversión directa de bits
        getFloat32 := func(data []byte) float32 {
            if len(data) < 4 { return 0 }
            return math.Float32frombits(binary.BigEndian.Uint32(data))
        }

        // Rellenar estructuras con los datos
        data.Timestamp=             unixTime
        data.ActivePower=           getFloat32(results[24:28])
        data.ReactivePower=         getFloat32(results[48:52])
        data.Voltage=               getFloat32(results[0:4])
        data.Current=               getFloat32(results[12:16])
        data.Frequency=             getFloat32(results[140:144])
        data.PowerFactor=           getFloat32(results[60:64])
        data.ImportActiveEnergy=    getFloat32(results[144:148])
        data.ExportActiveEnergy=    getFloat32(results[148:152])
        data.ImportReactiveEnergy=  getFloat32(results[152:156])
        data.ExportReactiveEnergy=  getFloat32(results[156:160])

        data.PotenciaMediaImportada, data.PotenciaMediaExportada, data.Ventana = potencia_media(unixTime,data.ActivePower)
        
        // Calcular y establecer el CRC32 
        data.Crc32 = calculateCRC32(data)

        // Mostrar los datos en formato JSON o texto
        if *jsonOutput {
            jsonData, err := json.Marshal(data)
            if err != nil {
                fmt.Fprintln(os.Stderr, "Error al generar JSON:", err)
                return
            }
            fmt.Fprintln(os.Stdout, string(jsonData))
        } else {
            fmt.Fprintf(os.Stdout, "Unix Time: %d\n", data.Timestamp)
            fmt.Fprintf(os.Stdout, "Active power: %.0f W\n", data.ActivePower)
            fmt.Fprintf(os.Stdout, "Reactive power: %.0f VAr\n", data.ReactivePower)
            fmt.Fprintf(os.Stdout, "Voltage: %.1f Volts\n", data.Voltage)
            fmt.Fprintf(os.Stdout, "Current: %.3f Amps\n", data.Current)
            fmt.Fprintf(os.Stdout, "Frequency: %.2f Hz\n", data.Frequency)
            fmt.Fprintf(os.Stdout, "Power factor: %.2f\n", data.PowerFactor)
            fmt.Fprintf(os.Stdout, "Import active energy: %.0f kWh\n", data.ImportActiveEnergy)
            fmt.Fprintf(os.Stdout, "Export active energy: %.0f kWh\n", data.ExportActiveEnergy)
            fmt.Fprintf(os.Stdout, "Import reactive energy: %.0f kVarh\n", data.ImportReactiveEnergy)
            fmt.Fprintf(os.Stdout, "Export reactive energy: %.0f kVarh\n", data.ExportReactiveEnergy)
            fmt.Fprintf(os.Stdout, "Potencia media Importada: %.0f W\n", data.PotenciaMediaImportada)
            fmt.Fprintf(os.Stdout, "Potencia media Exportada: %.0f W\n", data.PotenciaMediaExportada)
            fmt.Fprintf(os.Stdout, "Ventana Potencias medias: %d s\n", data.Ventana)
        }
    }

    readAndPrint()

    if *waitInterval > 0 { // Si -i es > 0, el modo temporizado es implícito
        ticker := time.NewTicker(time.Duration(*waitInterval) * time.Second)
        defer ticker.Stop() // Asegura que el ticker se detenga al finalizar main
        for range ticker.C {  // Do periodic work
            readAndPrint()
        }
    } 
}
