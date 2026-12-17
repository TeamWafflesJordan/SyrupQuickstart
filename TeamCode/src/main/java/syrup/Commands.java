package syrup;
import java.util.LinkedHashMap;
/** Single-threaded timed outputs. Reusing a channel ends its previous command. */
public final class Commands {
    private static final class Task {long end;Runnable stop;}
    private final LinkedHashMap<String,Task> running=new LinkedHashMap<>();
    public void run(String channel,double seconds,Runnable start,Runnable stop){
        if(!(seconds>0&&seconds<=30)||channel==null||start==null||stop==null)throw new IllegalArgumentException();
        Task old=running.remove(channel);if(old!=null)old.stop.run();
        Task t=new Task();t.end=System.nanoTime()+(long)(seconds*1e9);t.stop=stop;
        running.put(channel,t);start.run();
    }
    void tick(){
        long now=System.nanoTime();
        java.util.Iterator<Task> it=running.values().iterator();
        while(it.hasNext()){Task t=it.next();if(now>=t.end){it.remove();t.stop.run();}}
    }
    void cancel(){
        RuntimeException failure=null;
        for(Task t:running.values())try{t.stop.run();}catch(RuntimeException e){failure=e;}
        running.clear();if(failure!=null)throw failure;
    }
}
