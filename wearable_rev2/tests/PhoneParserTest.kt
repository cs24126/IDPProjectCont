import com.kinetism.domain.sensor.FrameParser
import com.kinetism.domain.sensor.FrameResult

fun main() {
    val lines = System.`in`.bufferedReader(Charsets.UTF_8).readLines()
    check(lines.size == 3)
    for ((i, line) in lines.withIndex()) {
        val frame = (FrameParser.parse(line.toByteArray(Charsets.UTF_8)) as FrameResult.Ok).frame
        check(frame.upper?.x == -1.0)
        if (i == 1) check(frame.forearm == null) else check(frame.forearm?.z == 1.0)
    }
    check(FrameParser.parse(lines.first() + "," + lines.last()) is FrameResult.Err)
    check(FrameParser.parse("0,0,0,0,0,0,0,0") is FrameResult.Err)
    println("PASS: Android parsed paired, upper-only and recovered firmware frames")
}
