package main

import (
    "encoding/json"
    "flag"
    "fmt"
    "os"
    "time"
    "github.com/goburrow/modbus"
    "bytes"
    "encoding/binary"
    "syscall"
    "unsafe"
    "hash/crc32"
    "math"
)

const (
    version = "0.28" 
    
    //0.23 Cambia punto de toma de timestap despues de recibir datos
    //0.26 Nueva funcion para calculo simultaneo PotenciaMediaImportada y PotenciaMediaExportada teniendo en cuenta si potencia positiva o negativa 
    //0.27 Eliminacion de la vieja estructura de datos para tiempo Unix 32bits
    //0.28 Inclusión de parametro -m numero de muestras-segundo para potencia media (default 900) y cambio de -w por -i (intervalo de muestreo, default 2).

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

// Interpolar valores entre dos índices utilizando aritmética modular
func interpolar(samples []float32, startIdx int32, endIdx int32, value float32) {
    numPoints := (endIdx - startIdx + numSamples) % numSamples
	startValue:=samples[startIdx]
	//En samples se actualizan los valores interpolados , no los valores obtenidos 
    for i := int32(1); i <= numPoints; i++ {
        currentIdx := int32((startIdx + i) % numSamples)
        t := float32(i) / float32(numPoints)
        samples[currentIdx] = (1-t)*startValue + t*value
    }
}

// Funcion y variables globales que devuelve la potencia media importada, la potencia media exportada y la ventana de integración
var numSamples      int32           // Numero de muestras a un segundo por muestras
var samplesImp[]    float32         // para almacenar los valores de potencia importada para calculo de media
var samplesExp[]    float32         //para almacenar valores de potencia exportada para calculo de media
var ventana         int32 = 1       // Ventana empieza con valor 1 y se va incrementando
var area_imp        float32 = 0.0
var area_exp        float32 = 0.0
var prevIndex       int32 = -1      // Inicializar a -1 para indicar que no hay un índice previo

func potencia_media(unixTime int64, value float32) (float32, float32, int32){
	var pot_med_imp float32
    var pot_med_exp float32
    var valueImp    float32
    var valueExp    float32

    // Si la potencia es positiva se acumula en los valores importados y si es negativa en valores exportados
    if value>=0 {
        valueImp=value
        valueExp=0

    } else{
        valueImp=0
        valueExp=-value
    }

	// Calcular el índice como el módulo del número de muestras del tiempo Unix
	index:= int32(unixTime % int64(numSamples))
 	
	// Si no es la primera iteración, 
	if prevIndex != -1 {
		// Restar de las  `areas` los valores que van a ser sustituidos
		delta := (index - prevIndex + numSamples) % numSamples
		for i := prevIndex+1; i <= prevIndex+ delta; i++ {
			area_imp    -= samplesImp[i%numSamples]
            area_exp    -= samplesExp[i%numSamples]
		}
		//interpolar los valores entre el índice anterior y el índice actual
		interpolar(samplesImp,  prevIndex, index, valueImp)
        interpolar(samplesExp,  prevIndex, index, valueExp)

		// Sumar los valores estrictamente interpolados a `area`
		for i := prevIndex+1; i < prevIndex+ delta; i++ {
			area_imp    += samplesImp[i%numSamples]
            area_exp    += samplesExp[i%numSamples]
		}
		
		// Actualizar `ventana`
		if ventana < numSamples {
			ventana += delta
			if ventana>numSamples {
				ventana = numSamples
			}
		} 
	}
	// Guardar el índice y el valor actuales para la próxima iteración
	prevIndex = index
	
    // Almacena los valores de potencia en el índice correspondiente
	samplesImp[index] = valueImp
    samplesExp[index] = valueExp

    // Añadir el valor al `area` ya que no se sumo como interpolado
	area_imp += valueImp
    area_exp += valueExp

	// Calcular potencias medias 
	pot_med_imp = area_imp / float32(ventana)
    pot_med_exp = area_exp / float32(ventana)

    return pot_med_imp, pot_med_exp, ventana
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
    waitInterval := flag.Int("i", 2, "Intervalo de consulta a medidor en segundos")
    loop := flag.Bool("t", false, "Intervalo de lectura temporizada en segundos")
    baudRate := flag.Int("v", 2400, "Velocidad en baudios para comunicación serie con medidor")
    slaveId := flag.Int("s", 1, "Dirección del dispositivo esclavo")
    nmuestras := flag.Int("m", 900, "Número de muestras para potencias medias")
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
    samplesImp  = make([]float32, numSamples)
    samplesExp  = make([]float32, numSamples)

	ficheroAbierto := false 

    var handler *modbus.RTUClientHandler
    var client modbus.Client

    // Función para realizar la lectura y mostrar los resultados
    readAndPrint := func() {

        if !ficheroAbierto {
            // Configurar el handler Modbus RTU sobre el dispositivo especificado
            handler = modbus.NewRTUClientHandler(*device)
            handler.BaudRate = *baudRate
            handler.Parity = "N"
            handler.DataBits = 8
            handler.StopBits = 1
            handler.SlaveId = byte(*slaveId)
            handler.Timeout = 1 * time.Second // Reducir el tiempo de espera

            // Conectar al dispositivo Modbus
            err := handler.Connect()
            if err != nil {
                fmt.Fprintln(os.Stderr, "Error al conectar:", err)
                time.Sleep(2 * time.Second) // Esperar 2 segundos antes de reintentar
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
    ticker := time.NewTicker(time.Duration(*waitInterval) * time.Second)
    readAndPrint()
    if *loop {
        for range ticker.C {  // Do periodic work
            readAndPrint()
        }
    } 
}
