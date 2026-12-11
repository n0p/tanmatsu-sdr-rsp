# Revisión de rendimiento: USB, front end, DSP y pantalla

Segunda pasada, 2026-12-10, sobre el árbol de trabajo sin commit (variante SDRplay nativa, `main/`,
`components/esp_rspdx`, `components/sdr_source`). Es una lectura del código, sin ejecutarlo en la
placa: los porcentajes son estimaciones salvo donde se dice otra cosa. Las respuestas de los filtros
que se citan se han calculado reproduciendo `dsp_design_lowpass()` (Kaiser, 60 dB) con los mismos
parámetros que usa `radio.c`.

Desde la primera revisión ya hay contadores para medir casi todo: `#STAT` da `cpu`, `dec`,
`stage1_us`, `chan_us`, `fps` y `blit_us`, y `#PERF` da `cb_permille` del callback USB del RSPdx.
Antes de dar por buena cualquier cifra de este documento conviene leerlos en la placa.

## Estado de las propuestas anteriores

| Propuesta | Estado | Nota |
|---|---|---|
| Sacar el halfband del callback USB (núcleo 0) | Pendiente | Sigue siendo lo primero (ver más abajo) |
| Stage 1 con SIMD int16 (PIE) | Hecho, pero desactivado | `#if 0` en `dsp.c:64` tras un cuelgue; el camino en C que queda es más lento que el original (problema A) |
| ISR del host USB fuera del núcleo del DSP | Pendiente | `sdr_install()` sigue llamándose desde `radio_task`, en el núcleo 1 (`radio.c:807`) |
| Retune incremental del RSPdx | Hecho | Sombra del MSi001 y del expansor; un paso dentro de la banda son 2 escrituras más 2 ms; el log baja a `ESP_LOGD`, que con `LOG_MAXIMUM_LEVEL=INFO` ni se compila |
| Quitar los `ESP_LOGI` del bucle de frame | Hecho | `g_loop_stage` se queda, es barato |
| Cascada por copia desde el otro framebuffer | Hecho, con CPU | `ui.c:632`; se comprobó que el selector de modo, que se repinta encima, no deja rastro. Queda la opción de DMA 2D/PPA |
| `sdr_flush()` en lugar de 64 lecturas | Hecho en el RSPdx | En la build RTL ha dejado de vaciar (problema B); hay una carrera entre núcleos en el RSPdx (problema D) |
| Retune del driver RTL sin esperar a los URBs | Pendiente | El driver sigue vendorizado sin cambios |
| FFT más barata | Parcial | Ajuste de 2048/1024/512/256 bins (`fft_bins_idx`); el radix-4 sigue pendiente |
| Widget de osciloscopio solo cuando cambia | Pendiente | `draw_widget()` repinta 200×140 en cada frame |
| Medir el blit | Hecho | `blit_us` en `#STAT` |
| Reserva de RAM interna DMA inútil en la build SDRplay | Pendiente | `radio.c:874` sigue reservando 8 × 16,9 KB aunque los URBs van a PSRAM |
| Fallo: ppm sin efecto en el RSPdx | Corregido | `rspdx_tune.c` aplica el ppm al PLL del MSi001 |
| Fallo: la rejilla de bloques no se volvía a sincronizar | Corregido | Comprueba `BVDB` en cada bloque, con una segunda cabecera como confirmación, y cuenta los `resyncs` |
| Prioridades en el README | Corregido | |

Hay dos funciones nuevas que no estaban en la propuesta: el modo VFO, con un NCO después del stage 1,
y la tasa de 576 kS/s, con un decimador 2:1 en el DSP. Ambas se revisan abajo.

## Problemas nuevos, por prioridad

### A. Con el PIE desactivado, el stage 1 cuesta el doble que antes

`stage1_init()` guarda los coeficientes intercalados I/Q con ceros en la mitad de las posiciones. Ese
formato tiene sentido con el producto vectorial del PIE. Con `DSP_HAVE_PIE` desactivado
(`dsp.c:64`), `dot_win()` (`dsp.c:98`) recorre en C los 2·ntaps valores, ceros incluidos, para I y
para Q. Además, `stage1_run()` convierte antes todo el bloque de CU8 a int16. Con 40 taps son 160 MAC
por salida más la conversión, frente a las 80 MAC con cargas de byte del bucle original. Calculo que el
stage 1 ronda el doble que la versión de la primera revisión. `#STAT stage1_us` lo confirmará.

El decimador 2:1 de 576 kS/s está peor. Hace 2 × 48 MAC por cada una de las 576 000 salidas por
segundo, unos 55 M MAC/s en C. El comentario de `radio.c:192` dice "about 1 % of core 1", pero eso
solo es cierto con PIE. Sin PIE puede rondar la mitad del núcleo 1.

Mientras el PIE no funcione, el camino en C de `stage1_run()` debería volver a ser el bucle compacto
de 4 taps sobre CU8. Da exactamente el mismo resultado, porque los coeficientes que faltan son cero.
`dec2` debería aprovechar la simetría de sus coeficientes (pre-sumar x[j] + x[N−1−j]), lo que reduce
los productos a la mitad. Y con la tasa de 576 kS/s, hasta que vuelva el PIE, conviene avisar de que
es cara.

Sobre la vuelta del PIE, he visto tres cosas en el código:

1. **Bucle desfasado un vector.** En `pie_dot()` (`dsp.c:76`), la forma `esp.vmulas.s16.xacc.ld.ip
   q0, x, 16, q0, q1` multiplica el contenido anterior de q0 y a la vez carga el siguiente. Sin
   precargar q0 y q2 antes del bucle, el primer producto usa basura y todo queda desplazado un vector.
   Así lo hacen las instrucciones `.ld.ip` del ESP32-S3; en el P4 hay que comprobarlo contra
   `dsps_dotprod_s16_arp4.S` de esp-dsp. Si es así, la autoprueba lo detectaría y se volvería al C,
   pero no explicaría el cuelgue.
2. **Activación manual del PIE.** `dsp_pie_check()` escribe `csrw 0x7f2` (`dsp.c:120`) para activar
   el PIE a mano, saltándose el cambio de contexto perezoso del port de FreeRTOS de IDF. Es la
   explicación más probable de un cuelgue nada más arrancar: si la dirección del CSR no es la de esta
   versión de IDF, la escritura da una excepción de instrucción ilegal. Y si lo es, el port no sabe que
   esa tarea usa el PIE. Lo más seguro es no tocar el CSR: basta ejecutar una instrucción PIE y dejar
   que el trap de IDF lo active y lo registre. Mejor todavía, usar `dsps_dotprod_s16` (`_arp4`) de
   esp-dsp, que funciona con ese mecanismo; en sus benchmarks hace 256 puntos en 208 ciclos.
3. **Alineación en el camino de 576 kS/s.** `s576_i16` (`radio.c:119`) no está declarado
   `DSP_ALIGNED16`, pero `stage1_run_s16()` le pasa la ventana directamente a `s1_block()`, que con
   PIE da por hecho que está alineada a 16 bytes. Con el PIE activado daría resultados erróneos o un
   fallo de carga, sin que la autoprueba lo vea porque usa sus propios arrays alineados. Hay que
   añadirle el atributo.

### B. En la build RTL, el retune ya no vacía las muestras viejas

`radio.c:689` llama a `sdr_flush()` si existe, y solo si no existe hace el bucle de lecturas con
timeout 0. `sdr_source_rtl.c:88` define `sdr_flush()` como una función vacía, convencido de que "the
zero-timeout sdr_read() loop ... keeps working". Pero ese bucle ya no se ejecuta, porque el símbolo
débil queda resuelto. Resultado: en la build RTL, tras cada retune, el DSP procesa lo que quedara en
el pull ring con la frecuencia anterior. Lo seguro son los URBs que el driver deja terminar durante
la pausa del retune (`drain_live_urbs`), cuyo callback los copia al ring: hasta 6 × 16 KB, unos 43 ms
de la frecuencia anterior. El driver solo reinicia el ring al parar (`esp_rtl_sdr.cpp:4583`), no al
cambiar de frecuencia. Se arregla poniendo el bucle de lecturas dentro del `sdr_flush()` de `sdr_source_rtl.c`.

### C. El margen del VFO en WFM se sale de la banda que pasa el stage 1

`soft_span()` (`radio.c:89`) deja mover el demodulador ±60 kHz en WFM sin retune. El canal de FM
ocupa ±100 kHz, así que con 60 kHz de desplazamiento su borde queda a 160 kHz. Eso está por encima
de los 144 kHz de Nyquist de la FI de 288 kHz, y a esa distancia el stage 1 ancho (40 taps a
1,152 MS/s) ya atenúa 12,4 dB. El borde se pliega y el estéreo/RDS se degrada. A 1,152 MS/s el stage
1 ancho es plano (−0,14 dB) solo hasta 100 kHz, así que en WFM no hay margen útil: `soft_span` debería
ser 0, o como mucho unos 10 kHz.

En los modos estrechos, 15 kHz es razonable. El borde del canal más ancho (±12,5 kHz) queda a
27,5 kHz, donde la pérdida es de 0,12 dB. Pero el rechazo de lo que se pliega desde el otro lado baja
de unos 62 dB (sin desplazamiento, a 131,5 kHz) a 37 dB (a 116,5 kHz). Con una señal fuerte a unos
115–130 kHz del canal se notará. A 576 kS/s el stage 1 es mucho más selectivo y el problema desaparece.

### D. Carrera entre núcleos en el `sdr_flush()` del RSPdx

`sdr_flush()` (`rspdx.c:631`) se ejecuta en el núcleo 1 y escribe `stage_n` y `carry_n`. Esas mismas
variables las usa `bulk_consume()` en el núcleo 0 en ese mismo momento. Además, `ring_drop_all()`
llama a `xStreamBufferReset()` mientras el callback puede estar escribiendo en el ring.
`xStreamBufferReset()` solo se niega si hay una tarea *bloqueada*, no si el productor está copiando en
otro núcleo. Si el reset cae en medio de un `xStreamBufferSend()`, el productor deja `xHead` donde lo
tenía y aparece un trozo de datos viejos.

El efecto práctico es pequeño, porque `flush_drop` tira además los 8 URBs siguientes. Aun así, lo
limpio es que `sdr_flush()` solo ponga `flush_drop` y deje que el callback, el único que escribe,
reinicie `stage_n` y `carry_n` y descarte lo que haya. Para el ring hay dos opciones:

- Que el consumidor lea y tire lo que haya, que es seguro con un único lector.
- Que el productor marque con un contador de "generación" y `sdr_read()` descarte lo anterior.

El `flush_drop--` del callback y el `flush_drop = 8` del otro núcleo tampoco son atómicos. Como mucho se
tira un URB de más o de menos.

El comentario de `ring_drop_all()` dice que la tarea DSP suele estar bloqueada en `sdr_read()`. Pero
`sdr_flush()` lo llama justamente esa tarea, así que nunca está bloqueada en ese momento.

### E. Rechazo de imagen del decimador 2:1 en WFM a 576 kS/s

En 576 kS/s el canal está a +144 kHz del flujo de 1,152 MS/s. Al decimar, en el canal WFM (44–244
kHz) caen las frecuencias de −532 a −332 kHz. `dec2` (33 taps redondeados a 40, −6 dB a 300 kHz)
solo atenúa 23 dB a 332 kHz y llega a 60 dB hacia 365 kHz. Así que el tercio inferior del canal de FM
recibe imágenes de emisoras situadas unos 480–510 kHz por debajo con poca atenuación. En los modos
estrechos, las imágenes vienen de unos 430 kHz y quedan a −70 dB, sin problema. Si WFM a 576 kS/s
importa, conviene bajar el corte hacia 260 kHz y subir a unos 48 taps, que con la simetría o con PIE
cuestan lo mismo que ahora.

### F. ¿Para qué es la tasa de 576 kS/s?

La cadena da las mismas salidas a 144 y 288 kHz con las dos tasas. Lo que cambia es el espectro
ancho, que pasa a cubrir 576 kHz con el doble de resolución, y un stage 1 más selectivo. Si el
objetivo es sobre todo el espectro, decimar todo el flujo es caro. Basta decimar solo la instantánea
que pide la UI (4096 muestras por frame, decenas de miles de MAC) o hacer una FFT de 4096 a 1,152
MS/s. Y si se quiere la selectividad para el VFO, sale más barato subir los taps del stage 1 a 1,152
MS/s que mantener `dec2`. No sé cuál es la intención, así que lo dejo como pregunta.

## Lo que sigue pendiente de la primera revisión

**Halfband del RSPdx en el núcleo 0.** `hb_block()` sigue en el callback USB (`rspdx.c:132`, tarea
`rspdx_usb`, prioridad 9, núcleo 0). Son unas 93 instrucciones por par a 1,152 MS/s, alrededor del 30
% del núcleo de la UI, y recuantiza a 8 bits. Las dos salidas siguen valiendo:

- Pasar 2,304 MS/s directos al DSP. El driver ya lo soporta y `dsp_set_rate()` tiene los taps; en ese
  caso `radio.c:840`, que fuerza `SRC_RATE_1152` en `sdr_start()`, tendría que dejar elegir.
- Mover el halfband al lado del consumidor, en el núcleo 1, con salida int16. Sería el mismo patrón
  que `dec2`, que ya funciona así.

Con PIE operativo, la segunda opción es casi gratis. Se ve en `#PERF cb_permille` y en el fps.

**ISR del host USB.** `usb_host_install()` se ejecuta en el contexto de `radio_task`, en el núcleo 1,
y la interrupción se asigna a ese núcleo. Llamar a `sdr_install()` desde `app_main` antes de
`radio_start()`, o desde una tarea corta en el núcleo 0, la saca del núcleo del DSP en las dos builds
sin tocar el driver RTL.

**Reserva de memoria.** Con `CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM=y` en la build SDRplay, los
8 × 16,9 KB internos que reserva `radio.c:874` no se usan. A la inversa, vale la pena probar esa
opción en la build RTL para quitarse el truco de la reserva.

**Retune del RTL.** `drain_live_urbs()` espera, sondeando cada 2 ms, hasta ~43 ms a que se llenen
URBs que luego se tiran (`esp_rtl_sdr.cpp:2495-2520`). Para el retune basta con halt/flush/clear sin
esperar. Hay que tener en cuenta el aviso del assert del DWC en `:3080`. Sería un parche local sobre el
driver vendorizado.

**Pantalla.** Primero, que `draw_widget()` (`ui.c:1390`) salga si `g_scope.seq` no ha cambiado y el
framebuffer ya lo tiene. Segundo, la FFT radix-4 de esp-dsp, que según sus benchmarks ahorra un 29 %
frente al radix-2. Tercero, si `blit_us` sale por encima de ~1 ms, sincronizar la caché solo de las
zonas tocadas. La copia de la cascada podría pasar al DMA 2D o al PPA si la CPU del núcleo 0 sigue
justa.

**USB.** Probar `CONFIG_USB_HOST_HW_BUFFER_BIAS_IN`. En el driver RTL, leer `streaming` y `pull_buf`
de forma atómica en `esp_rtl_sdr_read()` para que otra llamada de la API no la haga esperar.

**Robustez menor.** `fe_valid` y `fe_init` (`rspdx_tune.c`) no se reinician en `init_hw()`, a
diferencia de la sombra del MSi001. Hoy no importa porque el firmware solo se sube una vez por
arranque de la app, pero si algún día se reintenta tras desconectar, el primer retune se saltaría el
expansor.

## Ya está bien y no conviene tocarlo

Incluye lo nuevo:

- **Retune incremental del RSPdx**, con `reg2` siempre el último y reenviado cuando cambian 0, 3 o 5.
- **Resincronización por `BVDB`**, que pide una segunda cabecera para confirmar.
- **Copia de la cascada** con su control de desfase entre framebuffers y la vuelta al repintado
  completo cuando cambian las bandas.
- **Desglose de tiempos** en `#STAT`.
- **NCO del VFO** a 144/288 kHz, que cuesta muy poco.

Sigue valiendo lo de la primera revisión:

- **Driver RTL:** una sola copia por URB, ring sin locks y tareas USB que esperan sin sondear.
- **Stage 1:** el desplazamiento fs/4 plegado en los coeficientes.
- **Espectro:** se dibuja incremental con fondos precalculados.

## Orden sugerido

1. Arreglar B (vaciado en la build RTL) y C (`soft_span` de WFM). Son de una línea cada uno.
2. Devolver al stage 1 el camino compacto en C (A) para recuperar el rendimiento de antes, y
   alinear `s576_i16`.
3. Volver a activar el PIE con `dsps_dotprod_s16` o con el kernel corregido, sin `csrw`, probándolo
   primero a 1,152 MS/s.
4. Con el PIE funcionando, mover el halfband del RSPdx al núcleo 1 y hacer lo de la ISR USB.
5. Limpiar D, decidir F, y luego lo menor de pantalla y USB.

Fuentes externas: benchmarks de ESP-DSP
(https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-benchmarks.html) y
`esp_bm_results.csv` del repositorio espressif/esp-dsp.

## Aplicado el 2026-12-11

Todo lo anterior salvo lo que se indica al final, sobre la variante SDRplay nativa:

- **A (stage 1 en C)**: camino compacto `s1_block_cu8()`/`s1_block_s16c()` sobre los coeficientes
  `hI/hQ` (un tap por coeficiente; los ceros del vector intercalado ya no se recorren) y sin el pase
  CU8→int16. Verificado bit-idéntico contra el camino viejo con un test nativo: 28.368 muestras,
  decimación 8/4/2, entradas CU8 e int16, 0 discrepancias. `s576_i16` pasa a `DSP_ALIGNED16`.
- **PIE**: reactivado en compilación, con la precarga de `q0/q2` que faltaba (el `.ld.ip` desplazaba
  un vector) y **sin** el `csrw 0x7f2` manual. Ya no se prueba en el arranque: la sonda se dispara con
  el comando de consola `pie` y solo entonces stage 1/dec2 empiezan a usar el kernel. Si el kernel no
  da el mismo resultado, se queda en C.
- **B (build RTL)**: `sdr_flush()` en `sdr_source_rtl.c` vacía el anillo con lecturas de timeout cero.
- **C (WFM)**: `soft_span()` de WFM baja de 60 kHz a 10 kHz; con más, el borde del canal se plegaba.
- **D (carrera del `sdr_flush` RSPdx)**: solo pone `flush_drop`; el anillo lo vacía el consumidor, que
  es su único lector, y `stage_n`/`carry_n` los limpia el callback, que es su único escritor.
- **E (imágenes del decimador)**: 48 taps y corte a 260 kHz en vez de 40 y 300 kHz.
- **ISR del host USB**: `sdr_install()` se llama desde `app_main` (núcleo 0) vía `radio_install()`;
  `radio_task()` solo lo repite si nadie lo hizo.
- **Reserva de DMA interna**: se salta en la build SDRplay (los URBs van a PSRAM); deja ~135 KB libres.
- **`draw_widget()`**: sale si ese framebuffer ya muestra la traza (`wid_seq`), con reset en
  `raw_invalidate()`.
- **USB**: `CONFIG_USB_HOST_HW_BUFFER_BIAS_IN=y`.
- **Robustez**: `init_hw()` invalida también `fe_valid`/`fe_init`.
- **Prioridad de la UI**: el bucle corre en la tarea main, que IDF crea a `ESP_TASK_MAIN_PRIO` = **1**;
  `app_main` la sube a 5. Con 1, audio (12), USB (9) y consola (3) la adelantaban en cada frame.
- **esp-dsp**: añadido como dependencia y la FFT del espectro pasa por `dsps_fft2r_fc32` +
  `dsps_bit_rev_fc32` (variante arp4 en el P4), con el mismo contrato que la FFT propia.

Pendiente a propósito: el retune del driver RTL sin esperar a los URBs (solo afecta a la build RTL y
el documento avisa del assert del DWC), la copia de la cascada por DMA/PPA y la FFT radix-4 (con
esp-dsp ya no hace falta: su radix-2 arp4 es la que se usa). El blit está en 220–500 µs, por debajo
del umbral de ~1 ms que pedía tocar el sincronizado de caché.

### Medido en la placa (v59/v60, 2026-12-11)

TETRA, 391,3875 MHz, zoom, vfo=1, volumen 0:

| | antes (v58) | stage 1 compacto en C | + PIE |
|---|---|---|---|
| `stage1_us` | ~4.900 | 1.087 | **660–730** |
| `cpu` | 963 | 581 | **553** |
| `dec` | 190–232 | 209 | 254 |
| `fps` | 23,7 | 23,6 | 24,1 |
| `blit_us` | 387 | 616 | 264 |
| `drops` | 0 | 0 | 0 |

`pie=1` en la sonda a la primera, sin cuelgue: la precarga de `q0/q2` era el problema del kernel y
`csrw 0x7f2` no hacía falta. La sonda queda en `dsp_setup()`, así que el arranque ya usa el kernel.

Lo que queda del núcleo 0 es el callback USB: `#PERF cb_permille=431` (el halfband del RSPdx), que es
ahora el mayor coste de esa mitad del chip. Con el núcleo 1 en 55 % hay margen para moverlo allí.
